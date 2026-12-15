import logging
import math
import threading
import time
from contextlib import ExitStack
from typing import Any

from lerobot.cameras import make_cameras_from_configs
from lerobot.cameras.kinova_gen3_vision import KinovaGen3VisionCamera
from lerobot.utils.errors import DeviceAlreadyConnectedError, DeviceNotConnectedError

from ..robot import Robot
from ._client import KortexClient
from .config_kinova_gen3 import KinovaGen3Config

logger = logging.getLogger(__name__)
_KEYS = (*(f"joint_id_{i}.pos" for i in range(7)), "gripper.pos")
_HOME = (0.0, 15.0, 180.0, 230.0, 0.0, 55.0, 90.0, 0.0)


def _speed(error: float, gain: float, deadband: float, limit: float) -> float:
    if abs(error) <= deadband:
        return 0.0
    return max(-limit, min(limit, gain * error))


class KinovaGen3(Robot):
    config_class = KinovaGen3Config
    name = "kinova_gen3"
    record_sent_action = True

    def __init__(self, config: KinovaGen3Config) -> None:
        super().__init__(config)
        self.config = config
        self.cameras = make_cameras_from_configs(config.cameras)
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._resources = ExitStack()
        self._state: tuple[float, ...] = ()
        self._last_command = 0.0
        self._target: tuple[float, ...] | None = None
        self._error: Exception | None = None
        self._last_grip = 0.0
        self._last_grip_time = 0.0

    @property
    def action_features(self) -> dict[str, type]:
        return dict.fromkeys(_KEYS, float)

    @property
    def observation_features(self) -> dict[str, Any]:
        return {
            **self.action_features,
            **{key: (cam.height, cam.width, 3) for key, cam in self.cameras.items()},
        }

    @property
    def is_connected(self) -> bool:
        # Keep cleanup reachable from the CLI's finally block after an I/O failure.
        return self._thread is not None

    @property
    def is_calibrated(self) -> bool:
        return True

    def calibrate(self) -> None:
        """Factory calibration is managed by the Gen3 firmware."""

    def configure(self) -> None:
        """The SDK worker sets single-level servoing when opening the session."""

    @staticmethod
    def _measure(client: KortexClient) -> tuple[float, ...]:
        state = tuple(map(float, client.request(["read"])))
        if len(state) != 8 or not all(map(math.isfinite, state)):
            raise ValueError("Invalid Gen3 measurements")
        return state

    def connect(self, calibrate: bool = True) -> None:
        if self.is_connected:
            raise DeviceAlreadyConnectedError(str(self))
        with ExitStack() as startup, ExitStack() as resources:
            client = KortexClient(self.config)
            startup.callback(client.close)
            for cam in self.cameras.values():
                if isinstance(cam, KinovaGen3VisionCamera):
                    client.request(["vision", cam.capture_width, cam.capture_height, cam.fps])
                    time.sleep(2)
                cam.connect()
                resources.callback(cam.disconnect)
            self._state = self._measure(client)
            self._last_command = time.monotonic()
            self._target = _HOME if self.config.home_on_connect else None
            self._error = None
            self._last_grip = 0.0
            self._stop.clear()
            thread = threading.Thread(target=self._run, args=(client,), name="kinova-gen3", daemon=True)
            thread.start()
            startup.pop_all()  # The tracking thread now owns the client.
            self._thread = thread
            self._resources = resources.pop_all()

    def _check(self) -> None:
        if not self.is_connected:
            raise DeviceNotConnectedError(str(self))
        if self._error is not None:
            raise ConnectionError("Gen3 tracking stopped") from self._error

    def get_observation(self) -> dict[str, Any]:
        self._check()
        with self._lock:
            observation: dict[str, Any] = dict(zip(_KEYS, self._state, strict=True))
        for key, cam in self.cameras.items():
            observation[key] = cam.async_read(timeout_ms=500)
        return observation

    def send_action(self, action: dict[str, Any]) -> dict[str, float]:
        self._check()
        if action.keys() - set(_KEYS):
            raise ValueError("Unexpected Gen3 action keys")
        with self._lock:
            current = self._target or self._state
            target = tuple(float(action.get(key, old)) for key, old in zip(_KEYS, current, strict=True))
            if not all(map(math.isfinite, target)) or not 0 <= target[-1] <= 1:
                raise ValueError("Expected finite joint angles and gripper in [0, 1]")
            self._last_command = time.monotonic()
            self._target = target
            return dict(zip(_KEYS, target, strict=True))

    def hold(self) -> None:
        self._check()
        with self._lock:
            self._last_command = time.monotonic()
            self._target = self._state

    def _track(self, client: KortexClient, state: tuple[float, ...], target: tuple[float, ...]) -> None:
        cfg = self.config
        speeds = [
            _speed(
                (goal - actual + 180.0) % 360.0 - 180.0,
                cfg.kp_deg_per_deg,
                cfg.deadband_deg,
                cfg.max_speed_deg_s or cfg.speed,
            )
            for goal, actual in zip(target[:-1], state[:-1], strict=True)
        ]
        # Kortex gripper speed has the opposite sign to increasing position.
        grip = _speed(
            state[-1] - target[-1], cfg.gripper_kp_per_unit, cfg.gripper_deadband, cfg.gripper_max_speed
        )
        now = time.monotonic()
        refresh = grip != 0 and now - self._last_grip_time >= 1 / cfg.gripper_rate_hz
        changed = abs(grip - self._last_grip) > 1e-3 or (grip == 0 and self._last_grip != 0)
        client.request(["write", speeds, grip if changed or refresh else None])
        if changed or refresh:
            self._last_grip, self._last_grip_time = grip, now

    def _run(self, client: KortexClient) -> None:
        # Serialize reads and writes so an update never uses stale measurements.
        try:
            while not self._stop.is_set():
                start = time.monotonic()
                state = self._measure(client)
                with self._lock:
                    self._state = state
                    target = self._target
                    limit = self.config.command_timeout_s
                    expired = limit is not None and time.monotonic() - self._last_command >= limit
                    if target is not None and expired:
                        self._target = None
                if target is not None and not self.config.no_op and not self._stop.is_set():
                    if expired:
                        client.request(["write", [0.0] * 7, 0.0])
                        self._last_grip = 0.0
                    else:
                        self._track(client, state, target)
                self._stop.wait(max(0.0, 1 / self.config.tracker_rate_hz - (time.monotonic() - start)))
        except Exception as exc:
            self._error = exc
            logger.exception("Gen3 I/O failed")
        finally:
            # Signal EOF before camera teardown, even if a read or command failed.
            try:
                client.close()
            except Exception as exc:
                self._error = exc
                logger.exception("Kortex shutdown failed")

    def disconnect(self) -> None:
        if self._thread is None:
            raise DeviceNotConnectedError(str(self))
        self._stop.set()
        self._thread.join()
        self._thread = None
        self._resources.close()
