# Kinova Gen3 on LeRobot 0.7.2

Ported from [JHUAPL/lerobot-kinova-gen3](https://github.com/JHUAPL/lerobot-kinova-gen3/tree/0c7203b59d1fa00e74862936cd3c21dd5d3e443a) under Apache-2.0. This targets the seven-axis Gen3 with a single-finger feedback channel for its gripper. Verify Gen3 firmware compatibility with Kortex 2.5.0 before use. Gen3 Lite is outside this port.

## Installation on Linux

The Kortex 2.5.0.post6 wheel requires protobuf 3.20.0. The worker runs with its own Python and uses private stdin/stdout pipes. The main LeRobot environment keeps its existing protobuf. The wheel comes from the pinned upstream commit. See the [Kinova BSD notice](KINOVA_KORTEX_BSD-3-CLAUSE.txt) for binary redistribution terms.

Run from the root of the checkout. Skip the editable install if the LeRobot environment already has these extras. Only create the SDK environment once.

```bash
conda activate lerobot
python -m pip install -e ".[core_scripts,feetech]"
sha256sum -c kinova/SHA256SUMS
(umask 077 && python -m venv kinova/.venv)
kinova/.venv/bin/python -m pip install --only-binary=:all: kinova/kortex_api-2.5.0.post6-py3-none-any.whl
kinova/.venv/bin/python -m pip check
```

Set the SDK interpreter in each new terminal. The optional pytest check requires the test dependencies and uses simulated devices.

```bash
export KORTEX_PYTHON="$PWD/kinova/.venv/bin/python"
python -m pytest -q tests/robots/test_kinova_gen3.py
```

## Before connecting

The following commands use physical hardware. Confirm the work area is clear, emergency stop is accessible, and the hardware limits, calibration, leader pose and policy match the setup. There is no collision detection in this driver. Check each joint direction independently. Network delays, a stalled client or process failure can prevent stop commands from reaching the robot. Use physical safeguards.

Use KINOVA_PASSWORD in the environment. Passing kinova_pwd through the CLI can expose it in process listings and configuration logs. By default the account is admin and the password falls back to the upstream factory default. An empty kinova_user skips session creation.

```bash
read -rsp 'Kortex password ' KINOVA_PASSWORD
export KINOVA_PASSWORD
export GEN3_IP=192.168.1.10
export LEADER_PORT=/dev/ttyACM0
```

The default wrist stream follows robot.ip at rtsp://<ip>/color. The top camera uses OpenCV index 0. Set --robot.cameras='{}' to omit both. For a wrist camera alone, use the following argument.

```bash
--robot.cameras='{wrist: {type: kinova_gen3_vision, width: 640, height: 480, fps: 30}}'
```

The robot discovers one vision module, sets color stream resolution, 10 Mbps and frame rate, pauses continuous focus, then opens FFmpeg over RTSP. Supported settings include 320×240, 424×240, 480×270, 640×480, 1280×720 and 1920×1080 at 6, 15 or 30 FPS, subject to firmware. For 90°/270° rotation supply the dimensions after rotation. RTSP can lag. An external camera can be used alone with --robot.cameras='{top: {type: opencv, index_or_path: 0, width: 640, height: 480, fps: 30}}'.

## Control and recording

Unlike the original automatic home command, initial connection waits for the first action by default. Setting --robot.home_on_connect=true immediately tracks the upstream home pose [0, 15, 180, 230, 0, 55, 90] degrees and gripper 0. The fixed-action teleoperator emits **zero position targets** and can cause movement. Pair it with --robot.no_op=true to suppress both arm and gripper velocity output. This still opens a session and can configure cameras.

```bash
lerobot-teleoperate --robot.type=kinova_gen3 --robot.ip="$GEN3_IP" \
  --robot.no_op=true --robot.cameras='{}' --teleop.type=kinova_gen3_teleop_no_op

lerobot-calibrate --teleop.type=kinova_gen3_so101_leader \
  --teleop.port="$LEADER_PORT" --teleop.id=gen3_leader

lerobot-record --robot.type=kinova_gen3 --robot.ip="$GEN3_IP" \
  --teleop.type=kinova_gen3_so101_leader --teleop.port="$LEADER_PORT" --teleop.id=gen3_leader \
  --dataset.repo_id=local/gen3_demo --dataset.single_task="Pick up the cube" \
  --dataset.num_episodes=1 --dataset.push_to_hub=false
```

SO-101 uses degrees and its own calibration ID. For shoulder pan, shoulder lift, elbow flex, wrist flex, wrist roll and gripper inputs (p, l, e, f, r, g), output is [p, l+20, 180, -e-90, 0, 20-f, r, (100-g)/100]. The eight action and state keys are joint_id_0.pos through joint_id_6.pos followed by gripper.pos. Feedback uses measured joint angles. Targets can wrap across 360 degrees. Partial commands retain previous targets. Gripper position ranges from 0 to 1.

The control loop reads sensors before each update. Defaults are 50 Hz, proportional gain 1.5, 0.5° deadband and 20°/s cap (max_speed_deg_s overrides speed). The gripper uses gain 0.15, deadband 0.01, maximum speed 0.75 and 20 Hz refresh while moving. Actual frequency depends on RPC latency. action_timeout_duration bounds a worker response in seconds. The last target persists until replaced or disconnected.

## Policy evaluation

This LeRobot version uses lerobot-rollout for evaluation. Validate the checkpoint's camera names, feature order, units, FPS and starting pose before enabling motion. Replace the local checkpoint path below.

```bash
lerobot-rollout --strategy.type=episodic --policy.path=/path/to/pretrained_model \
  --robot.type=kinova_gen3 --robot.ip="$GEN3_IP" \
  --dataset.repo_id=local/gen3_eval --dataset.single_task="Pick up the cube" \
  --dataset.num_episodes=1 --dataset.push_to_hub=false
```

Replay uses lerobot-replay with --robot.type=kinova_gen3, the recorded dataset and an episode index. The CLI imports register Kinova types. Python users can import KinovaGen3 and KinovaGen3Config from lerobot.robots.kinova_gen3. The corresponding camera and teleoperators live under lerobot.cameras.kinova_gen3_vision, lerobot.teleoperators.kinova_gen3_so101_leader and lerobot.teleoperators.kinova_gen3_teleop_no_op.
