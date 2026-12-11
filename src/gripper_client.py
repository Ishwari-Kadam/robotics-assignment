import json
import time

from common import connect, new_client


class GripperClient:
    """Talks ProcessDataOut/In to gripper_iodd_node over MQTT."""
    def __init__(self, log):
        self.st, self.t, self.log = {}, 0.0, log  # last ProcessDataIn + arrival time
        self.c = new_client("pick_place")
        self.c.on_connect = lambda c, *_: [c.subscribe(t) for t in ("gripper/pd/in", "gripper/events")]
        self.c.on_message = self._msg
        connect(self.c)

    def _msg(self, c, u, m):
        if m.topic == "gripper/pd/in":
            self.st, self.t = json.loads(m.payload), time.monotonic()
        else:
            self.log(f"gripper event: {m.payload.decode()}")

    def _cmd(self, close, open_, bit, timeout=4.0):
        self.c.publish("gripper/pd/out/set", json.dumps({"CmdClose": close, "CmdOpen": open_}))
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if time.monotonic() - self.t < 1.0 and self.st.get(bit):  # fresh status with bit set
                return True
            time.sleep(0.02)
        return False

    def open(self): return self._cmd(0, 1, "GripperOpen")
    def close(self): return self._cmd(1, 0, "GripperClosed")
    def part_gripped(self): return time.monotonic() - self.t < 1.0 and bool(self.st.get("PartGripped"))
    def set_object(self, present): self.c.publish("gripper/sim/object_present", "1" if present else "0")
