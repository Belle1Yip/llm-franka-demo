"""Bridge ROS2 task commands to a Genesis Franka scene."""

import argparse
import datetime
import glob
import json
import os

import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

import genesis as gs

from llm_franka_bridge.vision import detect_by_segmentation, unproject_depth_to_world


HOME_QPOS = np.array([0.0, 0.0, 0.0, -1.57079, 0.0, 1.57079, -0.7853, 0.0, 0.0])
FINGER_OPEN = np.array([0.0, 0.0])
FINGER_CLOSED = np.array([0.04, 0.04])

PHASE_STEPS = 120
GRASP_STEPS = 60

PHASES = ["approach", "descend", "close", "lift", "place", "drop", "home"]


class GenesisBridge(Node):
    def __init__(self, record_video: bool = False, output_dir: str = "output") -> None:
        super().__init__("llm_franka_bridge")
        self.sub = self.create_subscription(
            String, "/task_command", self.on_task_command, 10
        )
        self.status_pub = self.create_publisher(String, "/bridge_status", 10)
        self.timer = self.create_timer(0.02, self.step_once)

        self.scene = None
        self.franka = None
        self.hand = None
        self.red_ball = None
        self.blue_box = None
        self.cam = None
        self.arm_qpos = HOME_QPOS[:7].copy()
        self.fingers = FINGER_OPEN.copy()
        self.object_positions: dict[str, np.ndarray] = {}
        self.grasped = False
        self.grasp_offset: np.ndarray | None = None
        self.drop_target: np.ndarray | None = None
        self.record_video = record_video
        self.output_dir = os.path.abspath(output_dir)
        self.frame_dir: str | None = None
        self.frame_count = 0
        self.phase = None
        self.phase_step = 0

        self._start_scene()
        self.get_logger().info("Genesis scene ready")

    def _start_scene(self) -> None:
        gs.init(backend=gs.cpu)
        scene = gs.Scene(show_viewer=False, show_FPS=False)
        scene.add_entity(gs.morphs.Plane())
        self.franka = scene.add_entity(
            gs.morphs.MJCF(file="xml/franka_emika_panda/panda.xml")
        )
        scene.add_entity(
            gs.morphs.Box(pos=(0.5, 0.0, 0.25), size=(0.6, 0.4, 0.05)),
            material=gs.materials.Rigid(),
        )
        self.red_ball = scene.add_entity(
            gs.morphs.Sphere(pos=(0.5, 0.0, 0.36), radius=0.04),
            material=gs.materials.Rigid(),
            surface=gs.surfaces.Default(color=(0.9, 0.1, 0.1)),
        )
        self.blue_box = scene.add_entity(
            gs.morphs.Box(pos=(0.5, 0.15, 0.33), size=(0.06, 0.06, 0.02)),
            material=gs.materials.Rigid(),
            surface=gs.surfaces.Default(color=(0.1, 0.2, 0.9)),
        )
        self.cam = scene.add_camera(
            res=(320, 240),
            pos=(1.2, 0.8, 1.0),
            lookat=(0.4, 0.0, 0.3),
            fov=50,
        )
        scene.build()

        self.scene = scene
        self.hand = self.franka.get_link("hand")
        self._control_qpos()

    def on_task_command(self, msg: String) -> None:
        try:
            task = json.loads(msg.data)
        except json.JSONDecodeError as exc:
            self._publish_status({"status": "error", "detail": f"invalid json: {exc}"})
            return

        action = task.get("action")
        if action != "pick_and_place":
            self._publish_status(
                {"status": "error", "detail": f"unsupported action: {action}"}
            )
            return

        if self.phase is not None:
            self._publish_status(
                {"status": "busy", "detail": f"already running: {self.phase}"}
            )
            return

        self._locate_objects()
        self.grasped = False
        self.grasp_offset = None
        self.drop_target = None
        if self.record_video:
            self._start_recording()
        self.phase = "approach"
        self.phase_step = 0
        self._publish_status({"status": "started", "action": action})

    def step_once(self) -> None:
        if self.scene is None:
            return

        if self.phase is not None:
            self._run_phase()
        else:
            self._control_qpos()
        self.scene.step()
        if self.drop_target is not None:
            self.red_ball.set_pos(
                self.drop_target, relative=False, zero_velocity=True
            )
        if self.grasped and self.grasp_offset is not None:
            hand_pos = np.asarray(
                self.hand.get_pos(relative=False), dtype=float
            )
            rotation = np.asarray(
                gs.utils.geom.quat_to_R(
                    self.hand.get_quat(relative=False)
                ),
                dtype=float,
            )
            target = hand_pos + rotation @ self.grasp_offset
            self.red_ball.set_pos(target, relative=False, zero_velocity=True)
        self._capture_frame_if_needed()

    def _run_phase(self) -> None:
        self.phase_step += 1

        if self.phase == "approach":
            pos = self._object_pos(self.red_ball, "red_ball")
            target = pos + np.array([0.0, 0.0, 0.15])
            self.arm_qpos = self._solve_ik(target)
            self.fingers = FINGER_OPEN.copy()
            self._advance_if_done(PHASE_STEPS, "descend")

        elif self.phase == "descend":
            pos = self._object_pos(self.red_ball, "red_ball")
            target = pos
            self.arm_qpos = self._solve_ik(target)
            self._advance_if_done(PHASE_STEPS, "close")

        elif self.phase == "close":
            self.fingers = FINGER_CLOSED.copy()
            self._advance_if_done(GRASP_STEPS, "lift")
            if self.phase == "lift" and not self.grasped:
                self.grasped = True
                hand_pos = np.asarray(
                    self.hand.get_pos(relative=False), dtype=float
                )
                rotation = np.asarray(
                    gs.utils.geom.quat_to_R(
                        self.hand.get_quat(relative=False)
                    ),
                    dtype=float,
                )
                ball_pos = self._object_pos(self.red_ball, "red_ball")
                self.grasp_offset = rotation.T @ (ball_pos - hand_pos)
                self.get_logger().info("grasped (kinematic attach)")

        elif self.phase == "lift":
            pos = self._object_pos(self.red_ball, "red_ball")
            target = pos + np.array([0.0, 0.0, 0.15])
            self.arm_qpos = self._solve_ik(target)
            self._advance_if_done(PHASE_STEPS, "place")

        elif self.phase == "place":
            target = self._placement_target()
            self.arm_qpos = self._solve_ik(target)
            self._advance_if_done(PHASE_STEPS, "drop")

        elif self.phase == "drop":
            self.fingers = FINGER_OPEN.copy()
            if self.phase_step == 1:
                self.grasped = False
                self.grasp_offset = None
                box_pos = self._object_pos(self.blue_box, "blue_box")
                self.drop_target = box_pos + np.array([0.0, 0.0, 0.06])
                self.red_ball.set_pos(
                    self.drop_target, relative=False, zero_velocity=True
                )
            self._advance_if_done(GRASP_STEPS, "home")

        elif self.phase == "home":
            self.arm_qpos = HOME_QPOS[:7].copy()
            self.fingers = FINGER_OPEN.copy()
            self._advance_if_done(PHASE_STEPS, None)
            if self.phase is None:
                self.drop_target = None
                self._publish_status({"status": "done"})
                self.get_logger().info(
                    "result: "
                    f"red_ball={self.red_ball.get_pos(relative=False).tolist()} "
                    f"blue_box={self.blue_box.get_pos(relative=False).tolist()}"
                )
                self._finish_video()

        self._control_qpos()

    def _advance_if_done(self, limit: int, next_phase: str | None) -> None:
        if self.phase_step >= limit:
            self.phase = next_phase
            self.phase_step = 0
            if next_phase is not None:
                self.get_logger().info(f"phase -> {next_phase}")

    def _solve_ik(self, target) -> np.ndarray:
        qpos = self.franka.inverse_kinematics(
            link=self.hand,
            pos=target,
            local_point=np.array([0.0, 0.0, 0.1]),
        )
        qpos = np.asarray(qpos, dtype=float).copy()
        return qpos[:7]

    def _control_qpos(self) -> None:
        self.franka.control_dofs_position(
            np.concatenate([self.arm_qpos, self.fingers])
        )

    def _object_pos(self, entity, name: str) -> np.ndarray:
        if name in self.object_positions:
            return self.object_positions[name]
        return np.asarray(entity.get_pos(relative=False), dtype=float)

    def _placement_target(self) -> np.ndarray:
        box_pos = self._object_pos(self.blue_box, "blue_box")
        return box_pos + np.array([0.0, 0.0, 0.05])

    def _locate_objects(self) -> None:
        rgb, depth, seg, _ = self.cam.render(rgb=True, depth=True, segmentation=True)
        pointcloud = unproject_depth_to_world(
            np.asarray(depth, dtype=float),
            self.cam.f,
            self.cam.cx,
            self.cam.cy,
            self.cam.transform,
        )
        index_by_name = {
            "red_ball": self.red_ball.links[0].idx + 1,
            "blue_box": self.blue_box.links[0].idx + 1,
        }
        detections = detect_by_segmentation(
            np.asarray(rgb, dtype=np.uint8),
            np.asarray(seg),
            pointcloud,
            index_by_name,
        )
        self.object_positions.update(detections)
        self.get_logger().info(
            f"vision: { {k: v.tolist() for k, v in detections.items()} }"
        )

    def _publish_status(self, payload: dict) -> None:
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        self.status_pub.publish(msg)
        self.get_logger().info(msg.data)

    def _start_recording(self) -> None:
        stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        os.makedirs(self.output_dir, exist_ok=True)
        self.frame_dir = os.path.join(self.output_dir, f"llm_franka_frames_{stamp}")
        os.makedirs(self.frame_dir, exist_ok=True)
        self.frame_count = 0
        self.get_logger().info(f"video frames -> {self.frame_dir}")

    def _capture_frame_if_needed(self) -> None:
        if not self.record_video or self.frame_dir is None:
            return
        if self.phase is not None and self.frame_count % 5 == 0:
            rgb, _, _, _ = self.cam.render(rgb=True, depth=False)
            path = os.path.join(self.frame_dir, f"frame_{self.frame_count:06d}.png")
            try:
                import imageio.v3 as iio

                iio.imwrite(path, rgb)
            except Exception:
                from PIL import Image

                Image.fromarray(rgb).save(path)
        self.frame_count += 1

    def _finish_video(self) -> None:
        if not self.record_video or self.frame_dir is None:
            return
        frames = sorted(glob.glob(os.path.join(self.frame_dir, "*.png")))
        if len(frames) < 2:
            self.get_logger().info("not enough frames for video")
            return

        from PIL import Image

        imgs = [np.asarray(Image.open(path)) for path in frames]
        video_path = os.path.join(self.output_dir, "llm_franka_demo.mp4")
        gs.tools.animate(imgs, video_path, fps=10)
        self.get_logger().info(f"video saved -> {video_path}")


def main(args=None) -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--record-video", action="store_true")
    parser.add_argument("--output-dir", default="output")
    parsed, _ = parser.parse_known_args()

    rclpy.init(args=args)
    node = GenesisBridge(
        record_video=parsed.record_video,
        output_dir=parsed.output_dir,
    )
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()
