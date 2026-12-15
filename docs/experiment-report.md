# Experiment Report: Language-Conditioned Franka Pick-and-Place

## Objective

Build a complete simulated embodied pipeline in which a natural-language command is parsed into a structured task, grounded in camera observations, converted to robot motion, and executed by a Franka Panda arm in Genesis.

The goal was not to train a new policy, but to validate the interfaces and coordinate conventions across language planning, perception, IK, and control.

## Architecture

```text
/user_command (String)
        |
        v
task_planner_node (OpenAI-compatible LLM or deterministic fallback)
        |
        v
/task_command (JSON)
        |
        v
llm_franka_bridge
        |
        +-- RGB + depth + segmentation from Genesis camera
        +-- median world coordinates for red_ball and blue_box
        +-- inverse_kinematics() for each waypoint
        +-- control_dofs_position() for arm and fingers
        |
        v
Genesis Franka simulation
```

The bridge publishes status updates on `/bridge_status` and records selected frames to disk when `--record-video` is used.

## Experimental Setup

| Component | Configuration |
| --- | --- |
| Host | Windows 11 + WSL 2 Ubuntu 24.04 |
| Middleware | ROS 2 Jazzy |
| Simulator | Genesis 1.3.1, CPU backend |
| Robot | Franka Emika Panda MJCF model |
| Planner | OpenAI-compatible endpoint or deterministic mock fallback |
| Perception | Raw RGB, depth and segmentation fused into a world-frame point cloud |
| Control | IK waypoints with a seven-phase state machine |

The original recorded run executed the command "place the red ball on the blue box" and completed the following sequence:

```text
started -> approach -> descend -> close -> lift -> place -> drop -> home -> done
```

The resulting ROS 2 bag lasted 23.4 seconds and contained 39 messages across `/user_command`, `/task_command`, and `/bridge_status`. The final positions logged by the bridge were:

```text
red_ball = [0.507, 0.156, 0.131]
blue_box = [0.499, 0.153, 0.056]
```

## Debugging and Engineering Findings

| Symptom | Root Cause | Resolution |
| --- | --- | --- |
| Segmentation mask did not match either object | Genesis segmentation labels are 1-based and correspond to link indices | Use `entity.links[0].idx + 1` |
| Object positions were offset from the rendered scene | Pose accessors used relative coordinates by default | Read and write with `relative=False` |
| Robot missed placement target | The end-effector frame and object center used inconsistent conventions | Define explicit world-frame target offsets |
| Fingers did not create a reliable physical grasp | The imported Franka tendons were approximated as independent joint actuators | Attach the object kinematically after closing to isolate the planning/control test |
| `Ctrl+C` raised an RCLError | `rclpy.shutdown()` could be called twice | Guard shutdown with `rclpy.ok()` |
| Ball moved during return-home | Object release happened before the arm cleared the placement area | Keep the drop target fixed until the arm reaches home |

## What the Experiment Demonstrates

1. A language-facing ROS 2 topic can be translated into a typed task representation and consumed by a robot-control node.
2. RGB, depth and segmentation data can be back-projected into a common world frame for manipulation targets.
3. A compact phase state machine is sufficient to coordinate approach, grasp transport, placement and status reporting.
4. Reproducible simulator logs and videos make interface and coordinate bugs observable.

## Limitations

- The recorded demonstration uses the deterministic fallback planner; the LLM path shares the same JSON schema but is not required for reproduction.
- Only two object classes and one tabletop arrangement are supported.
- The gripper uses kinematic attachment rather than a physics-validated grasp.
- The controller uses fixed phase durations and does not react to grasp failure or collisions.
- The environment is simulated; no real-robot calibration or safety layer is included.

## Research Extensions

- Replace the rule fallback with tool-using LLM planning and structured validation.
- Add learned semantic segmentation or open-vocabulary grounding.
- Replace kinematic attachment with a calibrated gripper model and force/tactile feedback.
- Introduce closed-loop failure detection, retry, and collision-aware motion planning.
- Port the ROS 2 command interface to a real Franka deployment with safety checks.
