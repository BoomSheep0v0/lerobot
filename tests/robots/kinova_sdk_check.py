"""Exercise real Kortex protobufs against fake services, without opening sockets."""

import importlib.util
import io
import json
import sys
from types import SimpleNamespace
from unittest.mock import MagicMock

spec = importlib.util.spec_from_file_location("worker", sys.argv[1])
worker = importlib.util.module_from_spec(spec)
spec.loader.exec_module(worker)
worker.TCPTransport = MagicMock()
worker.RouterClient = MagicMock()
worker.SessionManager = MagicMock()
worker.BaseClient = MagicMock()
worker.DeviceManagerClient = MagicMock()
worker.VisionConfigClient = MagicMock()
manager = worker.DeviceManagerClient.return_value
manager.ReadAllDevices.return_value.device_handle = [
    SimpleNamespace(device_type=worker.device.VISION, device_identifier=9)
]
client = worker.BaseClient.return_value
client.GetMeasuredJointAngles.return_value.joint_angles = [
    SimpleNamespace(joint_identifier=i, value=i) for i in reversed(range(7))
]
client.GetMeasuredGripperMovement.return_value.finger = [SimpleNamespace(value=0.25)]
if len(sys.argv) > 2 and sys.argv[2] == "pipe":
    worker.serve(sys.stdout)
    assert client.SendJointSpeedsCommand.call_count == 2
    assert client.SendGripperCommand.call_count == 2
    sys.exit(0)

messages = [
    {
        "ip": "unused",
        "port": 10000,
        "username": "test",
        "session": {"username": "test", "session_inactivity_timeout": 10000},
        "no_op": False,
    },
    ["vision", 640, 480, 30],
    ["read"],
    ["write", [1.0] * 7, -0.5],
]
sys.stdin = io.StringIO("".join(json.dumps(m) + "\n" for m in messages))
out = io.StringIO()
worker.serve(out)
assert json.loads(out.getvalue().splitlines()[2]) == [*range(7), 0.25]
settings, device_id = worker.VisionConfigClient.return_value.SetSensorSettings.call_args.args
assert settings.resolution == worker.vision.RESOLUTION_640x480 and device_id == 9
worker.VisionConfigClient.return_value.DoSensorFocusAction.assert_called_once()
motion, stop = client.SendJointSpeedsCommand.call_args_list
for call, expected_speed in ((motion, 1.0), (stop, 0.0)):
    joints = call.args[0].joint_speeds
    assert [(joint.joint_identifier, joint.value) for joint in joints] == [
        (index, expected_speed) for index in range(7)
    ]
assert [c.args[0].gripper.finger[0].value for c in client.SendGripperCommand.call_args_list] == [-0.5, 0.0]
worker.SessionManager.return_value.CloseSession.assert_called_once()
worker.TCPTransport.return_value.disconnect.assert_called_once()
