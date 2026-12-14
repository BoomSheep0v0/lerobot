"""Standalone Kortex worker. Only the SDK interpreter imports its legacy protobuf."""

import json
import sys
from contextlib import ExitStack, redirect_stdout
from typing import Any, TextIO

from kortex_api.autogen.client_stubs.BaseClientRpc import BaseClient
from kortex_api.autogen.client_stubs.DeviceManagerClientRpc import DeviceManagerClient
from kortex_api.autogen.client_stubs.VisionConfigClientRpc import VisionConfigClient
from kortex_api.autogen.messages import (
    Base_pb2 as base,
    DeviceConfig_pb2 as device,
    Session_pb2 as session,
    VisionConfig_pb2 as vision,
)
from kortex_api.RouterClient import RouterClient, RouterClientSendOptions
from kortex_api.SessionManager import SessionManager
from kortex_api.TCPTransport import TCPTransport


def configure_vision(manager: Any, client: Any, width: int, height: int, fps: int) -> None:
    ids = [
        d.device_identifier for d in manager.ReadAllDevices().device_handle if d.device_type == device.VISION
    ]
    if len(ids) != 1:
        raise RuntimeError(f"Expected one vision module, found {len(ids)}")
    settings = vision.SensorSettings(
        sensor=vision.SENSOR_COLOR,
        bit_rate=vision.BITRATE_10_MBPS,
        resolution=getattr(vision, f"RESOLUTION_{width}x{height}"),
        frame_rate=getattr(vision, f"FRAMERATE_{fps}_FPS"),
    )
    client.SetSensorSettings(settings, ids[0])
    focus = vision.SensorFocusAction(
        sensor=vision.SENSOR_COLOR, focus_action=vision.FOCUSACTION_PAUSE_CONTINUOUS_FOCUS
    )
    client.DoSensorFocusAction(focus, ids[0])


def measure(client: Any) -> list[float]:
    joints = sorted(client.GetMeasuredJointAngles().joint_angles, key=lambda j: j.joint_identifier)
    if [j.joint_identifier for j in joints] != list(range(7)):
        raise ValueError("Expected seven Gen3 joints numbered 0 to 6")
    grip = client.GetMeasuredGripperMovement(base.GripperRequest(mode=base.GRIPPER_POSITION))
    return [j.value for j in joints] + [grip.finger[0].value]


def move(client: Any, speeds: list[float]) -> None:
    command = base.JointSpeeds()
    for index, speed in enumerate(speeds):
        # Kortex 2.8 removed duration. Older SDKs default it to zero.
        command.joint_speeds.add(joint_identifier=index, value=speed)
    client.SendJointSpeedsCommand(command)


def grip_speed(client: Any, speed: float) -> None:
    command = base.GripperCommand(mode=base.GRIPPER_SPEED)
    command.gripper.finger.add(finger_identifier=0, value=speed)
    client.SendGripperCommand(command)


def serve(output: TextIO) -> None:
    with ExitStack() as stack:
        config = json.loads(input())
        transport = TCPTransport()
        router = RouterClient(transport, RouterClient.basicErrorCallback)
        transport.connect(config["ip"], config["port"])
        stack.callback(transport.disconnect)
        if config["username"]:
            manager = SessionManager(router)
            manager.CreateSession(session.CreateSessionInfo(**config["session"]))
            options = RouterClientSendOptions()
            options.timeout_ms = 1000
            stack.callback(manager.CloseSession, options)
        client = BaseClient(router)
        if not config["no_op"]:
            client.SetServoingMode(base.ServoingModeInformation(servoing_mode=base.SINGLE_LEVEL_SERVOING))
        print("null", file=output, flush=True)
        moving = False
        for line in sys.stdin:
            op, *args = json.loads(line)
            result = None
            if op == "vision":
                configure_vision(DeviceManagerClient(router), VisionConfigClient(router), *args)
            elif op == "read":
                result = measure(client)
            elif op == "write" and not config["no_op"]:
                if not moving:
                    stack.callback(grip_speed, client, 0.0)
                    stack.callback(move, client, [0.0] * 7)
                    moving = True
                move(client, args[0])
                if args[1] is not None:
                    grip_speed(client, args[1])
            elif op == "close":
                return
            else:
                raise ValueError("Unsupported Kortex operation")
            print(json.dumps(result, allow_nan=False), file=output, flush=True)


if __name__ == "__main__":
    # Keep SDK diagnostics out of the JSON pipe.
    with redirect_stdout(sys.stderr):
        if sys.__stdout__ is None:
            raise RuntimeError("Kortex requires an output pipe")
        serve(sys.__stdout__)
