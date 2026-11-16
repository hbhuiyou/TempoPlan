"""Sensor/action interface. No simulator imports, object poses or layout offsets."""
import json
import os
from pathlib import Path
import time
import uuid


class RobotAPI:
    def __init__(self, exchange=None, timeout=180):
        self.exchange = Path(exchange or os.environ["CAP_EXCHANGE"]).resolve()
        self.timeout = timeout

    def call(self, op, **args):
        token = uuid.uuid4().hex
        request = self.exchange / "requests" / (token + ".json")
        temporary = request.with_suffix(".tmp")
        temporary.write_text(json.dumps({"id": token, "op": op, "args": args}, allow_nan=False))
        temporary.replace(request)
        reply = self.exchange / "replies" / request.name
        deadline = time.monotonic() + self.timeout
        while not reply.exists():
            if time.monotonic() >= deadline:
                raise TimeoutError(f"Simulator did not answer {op}: {token}")
            time.sleep(.05)
        result = json.loads(reply.read_text())
        if "error" in result:
            raise RuntimeError(result["error"])
        return result["result"]

    def observe(self):
        return self.call("observe")

    def move_relative(self, xyz_m, measurement_id, speed_m_s=.15):
        """World-frame translation of panda_hand. At most 10 cm per call."""
        return self.call("move_relative", xyz_m=list(xyz_m), measurement_id=measurement_id, speed_m_s=speed_m_s)

    def rotate_tool(self, rotation_vector_rad, measurement_id):
        """World-frame axis-angle, left multiplied; at most 0.35 rad per call."""
        return self.call("rotate_tool", rotation_vector_rad=list(rotation_vector_rad), measurement_id=measurement_id)

    def open_gripper(self, measurement_id):
        return self.call("open_gripper", measurement_id=measurement_id)

    def close_gripper(self, measurement_id):
        return self.call("close_gripper", measurement_id=measurement_id)

    def hold(self, seconds, measurement_id):
        return self.call("hold", seconds=seconds, measurement_id=measurement_id)

    def finish(self):
        return self.call("finish")
