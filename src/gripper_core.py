"""TG-200 behaviour model (ROS-free, testable) + MQTT bridge.

MQTT topics (JSON payloads, see README):
  gripper/pd/out/set          -> {"CmdClose":1,"CmdOpen":0} (merged onto current bits) or a raw int
  gripper/pd/out              <- accepted ProcessDataOut (retained)
  gripper/pd/in               <- {"PartGripped":..,"GripperOpen":..,"GripperClosed":..,"raw":n} (retained)
  gripper/param/<name|index>/set -> value;   gripper/param/<name>  <- current value (retained)
  gripper/param/result        <- {"param":..,"ok":bool,"error":..}
  gripper/events              <- {"type":..,"msg":..}
  gripper/sim/object_present  -> "1"/"0" test hook: is there a part between the fingers?
  gripper/info                <- layout parsed from the IODD (retained)
"""
import json
import threading
import time

from common import connect, new_client


class GripperSim:
    OBJ = 0.6  # finger position (0 open .. 1 fully closed) at which a part stops the fingers

    def __init__(self, io, travel_s=1.0, clock=time.monotonic):
        self.io, self.travel, self.clock = io, travel_s, clock
        self.pos = self.target = 0.0
        self.out = 0
        self.object_present = True
        self.params = {n: p.default for n, p in io.params.items()}
        self.events = []
        self._t = clock()
        self._was_closed = False

    # -- process data -------------------------------------------------
    def _bit(self, raw, name):
        return (raw >> self.io.pd_out[name]) & 1

    def set_out(self, raw):
        close, open_ = self._bit(raw, "CmdClose"), self._bit(raw, "CmdOpen")
        if close and open_:  # conflicting commands: reject, keep doing what we were doing
            self.events.append(("conflict", "CmdClose and CmdOpen both 1 - rejected, previous command kept"))
            return False
        self.out = raw
        self.target = 1.0 if close else 0.0 if open_ else self.pos  # both 0 = hold
        return True

    def status(self):
        stop = self.OBJ if self.object_present else 1.0
        closed = self.target == 1.0 and self.pos >= stop - 1e-9
        opened = self.target == 0.0 and self.pos <= 1e-9
        return {"PartGripped": int(closed and self.object_present),
                "GripperOpen": int(opened), "GripperClosed": int(closed)}

    def pd_in_raw(self):
        return sum(v << self.io.pd_in[k] for k, v in self.status().items())

    def tick(self):
        now = self.clock()
        step = (now - self._t) / self.travel  # full stroke takes `travel` seconds
        self._t = now
        stop = self.OBJ if self.object_present else 1.0
        if self.target > self.pos:
            self.pos = min(self.pos + step, self.target, max(stop, self.pos))
        elif self.target < self.pos:
            self.pos = max(self.pos - step, self.target)
        closed = bool(self.status()["GripperClosed"])
        if closed and not self._was_closed and "CycleCounter" in self.params:
            self.params["CycleCounter"] = (self.params["CycleCounter"] + 1) % 2 ** self.io.params["CycleCounter"].bits
        self._was_closed = closed

    # -- acyclic parameters -------------------------------------------
    def write_param(self, key, val):
        name = self.io.param_name(key)
        if name == "SystemCommand":
            if str(val) == str(self.io.restore_cmd):
                self.params["GrippingForce"] = self.io.params["GrippingForce"].default
                return True, ""
            return False, "unsupported system command"
        if name is None:
            return False, "unknown parameter"
        p = self.io.params[name]
        if "w" not in p.access:
            return False, f"{name} is read-only ({p.access})"
        try:
            v = int(val)
        except (TypeError, ValueError):
            return False, "value must be an integer"
        if not 0 <= v < 2 ** p.bits:
            return False, f"out of range 0..{2 ** p.bits - 1}"
        self.params[name] = v
        return True, ""


class Bridge:
    def __init__(self, io, sim):
        self.io, self.sim, self.lock = io, sim, threading.Lock()
        self._last_in, self._last_params, self._t_pub = None, {}, 0
        self.c = new_client("gripper_iodd")
        self.c.on_connect = self._on_connect
        self.c.on_message = self._on_message
        connect(self.c)

    def _on_connect(self, c, *_):
        for t in ("gripper/pd/out/set", "gripper/param/+/set", "gripper/sim/object_present"):
            c.subscribe(t)
        info = {"pd_in": self.io.pd_in, "pd_out": self.io.pd_out,
                "params": {n: vars(p) for n, p in self.io.params.items()}}
        c.publish("gripper/info", json.dumps(info), retain=True)

    def _pub(self, topic, obj, retain=False):
        self.c.publish(topic, obj if isinstance(obj, str) else json.dumps(obj), retain=retain)

    def _on_message(self, c, u, m):
        t, p = m.topic, m.payload.decode().strip()
        with self.lock:
            if t == "gripper/pd/out/set":
                self._set_out(p)
            elif t == "gripper/sim/object_present":
                self.sim.object_present = p.lower() in ("1", "true")
            elif t.startswith("gripper/param/") and t.endswith("/set"):
                key = t.split("/")[2]
                ok, err = self.sim.write_param(key, p)
                self._pub("gripper/param/result", {"param": key, "ok": ok, "error": err})
            self._flush_events()

    def _set_out(self, payload):
        raw = self.sim.out
        try:
            data = json.loads(payload)
            if isinstance(data, dict):
                for k, v in data.items():
                    if k not in self.io.pd_out:
                        self.sim.events.append(("bad_command", f"unknown ProcessDataOut item {k}"))
                        return
                    raw = (raw | 1 << self.io.pd_out[k]) if v else (raw & ~(1 << self.io.pd_out[k]))
            else:
                raw = int(data)
        except (ValueError, TypeError):
            self.sim.events.append(("bad_command", f"unparsable payload {payload!r}"))
            return
        if self.sim.set_out(raw):
            self._pub("gripper/pd/out", {**{k: (raw >> o) & 1 for k, o in self.io.pd_out.items()}, "raw": raw}, True)

    def _flush_events(self):
        while self.sim.events:
            kind, msg = self.sim.events.pop(0)
            self._pub("gripper/events", {"type": kind, "msg": msg})

    def step(self):  # call at ~50 Hz
        with self.lock:
            self.sim.tick()
            st = {**self.sim.status(), "raw": self.sim.pd_in_raw()}
            now = time.monotonic()
            if st != self._last_in or now - self._t_pub > 0.5:
                self._pub("gripper/pd/in", st, True)
                self._last_in, self._t_pub = st, now
            for n, v in self.sim.params.items():
                if self._last_params.get(n) != v:
                    self._pub(f"gripper/param/{n}", str(v), True)
                    self._last_params[n] = v
            self._flush_events()
