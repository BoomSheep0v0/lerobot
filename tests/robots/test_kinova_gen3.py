import os
import subprocess
import threading
from pathlib import Path
from unittest.mock import MagicMock

import draccus
import pytest

from lerobot.cameras.kinova_gen3_vision import KinovaGen3VisionCameraConfig
from lerobot.robots import RobotConfig, make_robot_from_config
from lerobot.robots.kinova_gen3 import KinovaGen3, KinovaGen3Config, kinova_gen3
from lerobot.teleoperators import TeleoperatorConfig, make_teleoperator_from_config
from lerobot.teleoperators.kinova_gen3_so101_leader import KinovaGen3So101LeaderConfig
from lerobot.teleoperators.kinova_gen3_teleop_no_op import KinovaGen3TeleopNoOpConfig
from lerobot.teleoperators.so_leader import SO101Leader
from lerobot.utils.errors import DeviceNotConnectedError

pytestmark = pytest.mark.hardware


def test_factory_and_mapping(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    robot = make_robot_from_config(
        draccus.decode(RobotConfig, {"type": "kinova_gen3", "ip": "example.invalid"})
    )
    assert robot.cameras["wrist"].index_or_path == "rtsp://example.invalid/color"
    assert robot.observation_features["top"] == (480, 640, 3)
    zero = make_teleoperator_from_config(KinovaGen3TeleopNoOpConfig(calibration_dir=tmp_path))
    with zero:
        assert zero.get_action() == dict.fromkeys(robot.action_features, 0.0)
    cfg = draccus.decode(
        TeleoperatorConfig,
        {"type": "kinova_gen3_so101_leader", "port": "mock", "calibration_dir": str(tmp_path)},
    )
    leader = make_teleoperator_from_config(cfg)
    monkeypatch.setattr(
        SO101Leader,
        "get_action",
        lambda self: {
            "shoulder_pan.pos": 1.0,
            "shoulder_lift.pos": 2.0,
            "elbow_flex.pos": 3.0,
            "wrist_flex.pos": 4.0,
            "wrist_roll.pos": 5.0,
            "gripper.pos": 25.0,
        },
    )
    assert leader.action_features == robot.action_features == zero.action_features
    assert leader.get_action() == dict(
        zip(robot.action_features, [1.0, 22.0, 180.0, -93.0, 0.0, 16.0, 5.0, 0.75], strict=True)
    )
    with pytest.raises(ValueError):
        KinovaGen3So101LeaderConfig(port="mock", use_degrees=False)


@pytest.mark.parametrize("options", [{"fps": 12}, {"height": 300}])
def test_invalid_vision(options: dict[str, int]) -> None:
    with pytest.raises(ValueError):
        KinovaGen3VisionCameraConfig(**options)


def test_rtsp_and_cleanup(monkeypatch: pytest.MonkeyPatch) -> None:
    cfg = draccus.decode(
        RobotConfig,
        {
            "type": "kinova_gen3",
            "cameras": {
                "wrist": {
                    "type": "kinova_gen3_vision",
                    "index_or_path": "rtsp://example.invalid/color",
                    "width": 1280,
                    "height": 720,
                    "fps": 15,
                }
            },
        },
    )
    robot = make_robot_from_config(cfg)
    cam = robot.cameras["wrist"]
    assert cam.index_or_path == "rtsp://example.invalid/color"
    client = MagicMock()
    monkeypatch.setattr(kinova_gen3, "KortexClient", lambda cfg: client)
    monkeypatch.setattr(kinova_gen3.time, "sleep", lambda _: None)
    monkeypatch.setattr(cam, "connect", MagicMock(side_effect=ConnectionError))
    with pytest.raises(ConnectionError):
        robot.connect()
    client.request.assert_called_once_with(["vision", 1280, 720, 15])
    client.close.assert_called_once()
    assert not robot.is_connected


@pytest.mark.parametrize("no_op", [False, True])
def test_tracking(no_op: bool, monkeypatch: pytest.MonkeyPatch) -> None:
    wrote = threading.Event()
    observed = threading.Event()
    writes = []

    def request(msg: list) -> list[float] | None:
        if msg[0] == "read":
            observed.set()
            return [359.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.25]
        writes.append(msg)
        wrote.set()
        return None

    client = MagicMock(request=request)
    monkeypatch.setattr(kinova_gen3, "KortexClient", lambda cfg: client)
    robot = KinovaGen3(KinovaGen3Config(cameras={}, no_op=no_op))
    with pytest.raises(DeviceNotConnectedError):
        robot.send_action({})
    with robot:
        assert robot.get_observation()["joint_id_0.pos"] == 359.0
        assert not writes
        for value in [float("nan"), 1.2, -1.0]:
            with pytest.raises(ValueError):
                robot.send_action({"gripper.pos": value})
        result = robot.send_action(
            {"joint_id_0.pos": 1.0, "joint_id_1.pos": 0.8, "joint_id_2.pos": 90.0, "gripper.pos": 0.75}
        )
        assert list(result) == list(robot.action_features)
        observed.clear()
        assert observed.wait(1)
        if not no_op:
            assert wrote.wait(1)
            assert writes[0][1] == [3.0, 0.0, 20.0, 0.0, 0.0, 0.0, 0.0]
            assert writes[0][2] == pytest.approx(-0.075)
        robot.hold()
    assert not robot.is_connected
    assert bool(writes) is not no_op
    assert client.close.called


def test_home_and_measurement_failure(monkeypatch: pytest.MonkeyPatch) -> None:
    client = MagicMock()
    client.request.side_effect = [[0.0] * 8, [0.0] * 8, None, ConnectionError()]
    monkeypatch.setattr(kinova_gen3, "KortexClient", lambda cfg: client)
    with KinovaGen3(KinovaGen3Config(cameras={}, home_on_connect=True)) as robot:
        robot._thread.join(timeout=1)
        with pytest.raises(ConnectionError):
            robot.get_observation()
        assert client.request.call_args_list[2].args[0][1] == [0.0, 20.0, -20.0, -20.0, 0.0, 20.0, 20.0]
        assert client.close.called


@pytest.mark.skipif(not os.getenv("KORTEX_PYTHON"), reason="requires isolated Kortex SDK")
def test_sdk_messages() -> None:
    subprocess.run(
        [
            os.environ["KORTEX_PYTHON"],
            "-I",
            str(Path(__file__).with_name("kinova_sdk_check.py")),
            str(Path(kinova_gen3.__file__).with_name("_kortex.py")),
        ],
        check=True,
        timeout=20,
    )


@pytest.mark.dataset
def test_record_episode(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    import json

    import pyarrow.parquet as pq

    from lerobot.scripts import lerobot_record

    client = MagicMock()
    client.request.return_value = [1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 0.25]
    monkeypatch.setattr(kinova_gen3, "KortexClient", lambda cfg: client)
    events = dict.fromkeys(["stop_recording", "rerecord_episode", "exit_early"], False)
    monkeypatch.setattr(lerobot_record, "init_keyboard_listener", lambda **kwargs: (None, events))
    root = tmp_path / "episode"
    cfg = lerobot_record.RecordConfig(
        robot=KinovaGen3Config(cameras={}, no_op=True),
        teleop=KinovaGen3TeleopNoOpConfig(calibration_dir=tmp_path),
        dataset=lerobot_record.DatasetRecordConfig(
            repo_id="local/gen3",
            root=root,
            single_task="test",
            fps=10,
            episode_time_s=0.4,
            num_episodes=1,
            push_to_hub=False,
            video=False,
        ),
        play_sounds=False,
    )
    lerobot_record.record(cfg)
    info = json.loads((root / "meta/info.json").read_text())
    assert info["robot_type"] == "kinova_gen3"
    assert info["features"]["action"]["names"] == info["features"]["observation.state"]["names"]
    rows = pq.read_table(next((root / "data").rglob("*.parquet"))).to_pylist()
    assert rows[0]["action"] == [0.0] * 8
    assert rows[0]["observation.state"] == client.request.return_value


@pytest.mark.skipif(not os.getenv("KORTEX_PYTHON"), reason="requires isolated Kortex SDK")
def test_sdk_pipes(monkeypatch: pytest.MonkeyPatch) -> None:
    popen = subprocess.Popen

    def launch(args: list[str], **kwargs: object) -> subprocess.Popen:
        helper = Path(__file__).with_name("kinova_sdk_check.py")
        return popen([*args[:-1], str(helper), args[-1], "pipe"], **kwargs)

    monkeypatch.setattr(subprocess, "Popen", launch)
    client = kinova_gen3.KortexClient(KinovaGen3Config(ip="unused.invalid", kinova_pwd="test"))
    try:
        assert client.request(["read"]) == [*range(7), 0.25]
        client.request(["vision", 640, 480, 30])
        client.request(["write", [1.0] * 7, -0.5])
    finally:
        client.close()
    assert client.process.returncode == 0


def test_vision_local_video(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    import cv2
    import numpy as np

    from lerobot.cameras import Cv2Rotation, make_cameras_from_configs

    video = str(tmp_path / "wrist.avi")
    writer = cv2.VideoWriter(video, cv2.VideoWriter_fourcc(*"MJPG"), 30, (320, 240))
    assert writer.isOpened()
    try:
        for _ in range(60):
            writer.write(np.full((240, 320, 3), (0, 0, 255), dtype=np.uint8))
    finally:
        writer.release()
    cfg = KinovaGen3VisionCameraConfig(
        index_or_path=video, width=240, height=320, rotation=Cv2Rotation.ROTATE_90
    )
    cam = make_cameras_from_configs({"wrist": cfg})["wrist"]
    # The OpenCV thread starts before connect returns. Pace file reads like the live source.
    read_frame = cam._read_from_hardware

    def paced_frame() -> np.ndarray:
        cam.stop_event.wait(1 / cfg.fps)
        return read_frame()

    monkeypatch.setattr(cam, "_read_from_hardware", paced_frame)
    previous = os.environ.get("OPENCV_FFMPEG_CAPTURE_OPTIONS")
    cam.connect(warmup=False)
    try:
        frame = cam.async_read(timeout_ms=1000)
        assert frame.shape == (320, 240, 3)
        assert frame[0, 0, 0] > 240 and frame[0, 0, 2] < 10
        assert os.environ.get("OPENCV_FFMPEG_CAPTURE_OPTIONS") == previous
    finally:
        cam.disconnect()
