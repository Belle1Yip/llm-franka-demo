# Language-Conditioned Robotic Pick-and-Place with ROS 2 and Genesis

A research-oriented simulation prototype that connects language-conditioned task parsing, camera-based object localization, inverse kinematics, and a multi-phase execution state machine for a Franka Emika Panda robot.

![Simulated Franka pick-and-place demo](assets/demo.gif)

The recorded demo uses the deterministic planner fallback, so it reproduces without an API key. The same ROS 2 interface also supports an OpenAI-compatible chat-completions endpoint for free-form command parsing.

## Project Highlights

- **End-to-end embodied pipeline:** natural-language command -> structured JSON task -> perception -> IK-based control -> execution status.
- **ROS 2 architecture:** independent task-planner and Franka-bridge nodes communicate through `/user_command`, `/task_command`, and `/bridge_status`.
- **Camera-to-world localization:** RGB, depth, and segmentation outputs are fused into world-frame object coordinates.
- **Multi-phase manipulation:** approach, descend, close, lift, place, release, and return-home states are executed and logged.
- **Reproducible simulation:** the full demo runs in Genesis on CPU, including a 23.4-second ROS 2 bag and a recorded video.

## System Overview

```mermaid
flowchart LR
    U[User command topic] --> P[llm_task_planner<br/>LLM or deterministic fallback]
    P -->|/task_command JSON| B[llm_franka_bridge]
    B --> C[Genesis camera<br/>RGB + depth + segmentation]
    C --> L[World-frame object localization]
    L --> K[Franka inverse kinematics]
    K --> F[Seven-phase execution state machine]
    F --> G[Genesis Franka simulation]
    F -->|/bridge_status| S[Status and logging]
```

The planner converts a Chinese command such as `把红色球放到蓝色方块上` into a JSON task. The bridge then localizes the red ball and blue box, solves IK for each waypoint, drives the simulated joints, and publishes phase progress. If no `LLM_API_KEY` is configured, the planner uses a transparent rule-based parser with the same message contract.

## Recorded Demo

The provided demonstration executes:

```text
started -> approach -> descend -> close -> lift -> place -> drop -> home -> done
```

| Item | Result |
| --- | --- |
| Command | Move the red ball onto the blue box |
| ROS 2 bag duration | 23.4 s |
| Recorded messages | 39 |
| Red ball final position | `[0.507, 0.156, 0.131]` m |
| Blue box final position | `[0.499, 0.153, 0.056]` m |
| Simulator backend | Genesis 1.3.1, CPU |

The demo file is available at [`assets/demo.mp4`](assets/demo.mp4). The image below shows the manipulated objects and Franka scene:

![Franka simulation scene](assets/scene.png)

## Implemented Modules

| Module | Responsibility |
| --- | --- |
| `llm_task_planner` | Converts user text into a structured task JSON; supports an OpenAI-compatible LLM endpoint and deterministic fallback |
| `llm_franka_bridge` | Builds the Genesis scene, localizes objects, solves IK, executes the phase state machine, and records video |
| `scripts/publish_user_command.py` | Publishes test commands to `/user_command` |
| `scripts/publish_task_command.py` | Publishes raw task JSON to `/task_command` for bridge-only tests |

## Quick Start

### Prerequisites

- WSL 2 with Ubuntu 24.04 (the original setup used Windows 11 + WSL 2)
- ROS 2 Jazzy
- Python 3.12+
- Genesis 1.3.1

Install the Python dependencies in the ROS 2 environment:

```bash
pip install -r requirements.txt
```

Build both ROS 2 packages:

```bash
source /opt/ros/jazzy/setup.bash
cd ros2_ws
colcon build --symlink-install
source install/setup.bash
```

Run the demo in three terminals after sourcing both ROS 2 and the workspace:

```bash
# Terminal 1: simulator and robot bridge
ros2 run llm_franka_bridge bridge_node --record-video --output-dir output

# Terminal 2: task planner
ros2 run llm_task_planner task_planner_node

# Terminal 3: publish a user command
python3 scripts/publish_user_command.py --text "把红色球放到蓝色方块上"
```

### Optional LLM Planner

Without credentials, the planner uses its deterministic fallback. To enable an OpenAI-compatible model:

```bash
export LLM_API_KEY="your-key"
export LLM_BASE_URL="https://api.deepseek.com/v1"
export LLM_MODEL="deepseek-chat"
```

No key or private configuration is stored in this repository.

## Engineering Findings

The project required several simulator-level debugging fixes that are documented in [`docs/experiment-report.md`](docs/experiment-report.md):

- Genesis segmentation labels for objects are **1-based**, while link indices are 0-based; the bridge uses `links[0].idx + 1`.
- Pose reads and writes explicitly use world coordinates with `relative=False`.
- The gripper model in Genesis did not reliably reproduce tendon-driven grasping, so the prototype uses a **kinematic attach** during transport to isolate planning, perception, and control behavior.
- ROS 2 shutdown is guarded with `rclpy.ok()` to avoid double-shutdown errors.

## Scope and Limitations

This is a simulation integration prototype rather than a learned manipulation policy or a real-robot system. The current scope is intentionally narrow:

- one tabletop scene and two known object classes (`red_ball`, `blue_box`);
- fixed phase durations rather than closed-loop force or tactile feedback;
- segmentation-based localization rather than a learned vision model;
- kinematic attachment during transport;
- no collision-aware grasp synthesis or recovery behavior.

The project demonstrates the full perception-planning-control loop and exposes clear extension points for learned planners, learned perception, physical grippers, and real-robot deployment.

## Repository Layout

```text
llm-franka-demo/
├── assets/                    # Demo GIF, video and scene image
├── docs/experiment-report.md  # English technical report
├── ros2_ws/src/
│   ├── llm_franka_bridge/     # Perception, IK and execution node
│   └── llm_task_planner/      # LLM/fallback task parsing node
└── scripts/                   # Command publishers for testing
```

## License

See [`LICENSE`](LICENSE). Third-party simulator and robot assets retain their own licenses.
