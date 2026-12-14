import json
import os
import select
import subprocess
import sys
from contextlib import suppress
from pathlib import Path
from typing import Any

from .config_kinova_gen3 import KinovaGen3Config


class KortexClient:
    """One synchronous request at a time, over private pipes, without a network listener."""

    def __init__(self, config: KinovaGen3Config) -> None:
        self.timeout = config.action_timeout_duration
        python = os.environ.get("KORTEX_PYTHON", sys.executable)
        self.process = subprocess.Popen(
            [python, "-I", str(Path(__file__).with_name("_kortex.py"))],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            text=True,
        )
        try:
            self.request(
                {
                    "ip": config.ip,
                    "port": config.port,
                    "username": config.kinova_user,
                    "no_op": config.no_op,
                    "session": {
                        "username": config.kinova_user,
                        "password": config.kinova_pwd
                        if config.kinova_pwd is not None
                        else os.environ.get("KINOVA_PASSWORD", "admin"),
                        "session_inactivity_timeout": config.session_inactivity_timeout,
                        "connection_inactivity_timeout": config.connection_inactivity_timeout,
                    },
                }
            )
        except BaseException:
            # Preserve the original startup failure.
            with suppress(ConnectionError, subprocess.TimeoutExpired):
                self.close()
            raise

    def request(self, message: dict[str, Any] | list[Any]) -> Any:
        writer, reader = self.process.stdin, self.process.stdout
        if writer is None or reader is None:
            raise ConnectionError("Missing Kortex pipes")
        print(json.dumps(message, allow_nan=False), file=writer, flush=True)
        if not select.select([reader], [], [], self.timeout)[0]:
            raise TimeoutError("Kortex request timed out")
        line = reader.readline()
        if not line:
            raise ConnectionError("Kortex worker exited. Check KORTEX_PYTHON and SDK diagnostics.")
        return json.loads(line)

    def close(self) -> None:
        # EOF runs the worker's cleanup, including zero velocities before closing the session.
        if self.process.stdin and self.process.stdin.closed:
            return
        if self.process.stdin:
            self.process.stdin.close()
        try:
            status = self.process.wait(timeout=3)
            if status:
                raise ConnectionError(
                    f"Kortex exited with status {status}. Check KORTEX_PYTHON and SDK diagnostics."
                )
        except subprocess.TimeoutExpired:
            self.process.kill()
            self.process.wait()
            raise
        finally:
            if self.process.stdout:
                self.process.stdout.close()
