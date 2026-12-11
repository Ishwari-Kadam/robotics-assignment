"""Offline tests (no ROS, no broker): python3 tests/test_core.py
Uses a virtual clock, so the whole suite runs in well under a second."""
import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))
import iodd, pnp_logic as L
from gripper_core import GripperSim
from ur5e import SimArm, Unreachable, reachable

IODD = os.path.join(os.path.dirname(__file__), "..", "TwoGrip-TG200-IODD1.1.xml")
io = iodd.load(IODD)


class Clock:
    t = 0.0
    def __call__(self): return self.t


def world():
    ck = Clock(); sim = GripperSim(io, travel_s=1.0, clock=ck)
    class Grip:
        def _wait(self, bit):
            for _ in range(300):
                ck.t += 0.02; sim.tick()
                if sim.status()[bit]: return True
            return False
        def open(self): sim.set_out(1 << io.pd_out["CmdOpen"]); return self._wait("GripperOpen")
        def close(self): sim.set_out(1 << io.pd_out["CmdClose"]); return self._wait("GripperClosed")
        def part_gripped(self): return bool(sim.status()["PartGripped"])
    class Arm(SimArm):
        def move(self, target, guard=None):
            def g():
                ck.t += 0.05; sim.tick()
                if guard: guard()
            super().move(target, g)
    arm = Arm(dt=0.05, speed=3.0, sleep=lambda s: None)
    return ck, sim, Grip(), arm, None


def test_iodd():
    assert io.pd_out == {"CmdClose": 0, "CmdOpen": 1}
    assert io.pd_in == {"PartGripped": 0, "GripperOpen": 1, "GripperClosed": 2}
    assert (io.params["GrippingForce"].index, io.params["GrippingForce"].access, io.params["GrippingForce"].default) == (64, "rw", 50)
    assert (io.params["CycleCounter"].index, io.params["CycleCounter"].access) == (65, "ro")


def test_conflict_and_settling():
    ck = Clock(); s = GripperSim(io, 1.0, ck)
    assert s.status()["GripperOpen"] == 1
    assert s.set_out(0b01)                      # close
    ck.t += 0.3; s.tick()
    assert s.status() == {"PartGripped": 0, "GripperOpen": 0, "GripperClosed": 0}  # still travelling
    assert not s.set_out(0b11)                  # conflict rejected, closing continues
    assert s.events and s.events[0][0] == "conflict"
    ck.t += 1.0; s.tick()
    assert s.status() == {"PartGripped": 1, "GripperOpen": 0, "GripperClosed": 1}
    assert s.params["CycleCounter"] == 1


def test_params():
    s = GripperSim(io)
    assert s.write_param("CycleCounter", 5) == (False, "CycleCounter is read-only (ro)")
    assert s.write_param("65", 5)[0] is False   # by index too
    assert s.write_param("64", 80) == (True, "") and s.params["GrippingForce"] == 80
    assert not s.write_param("GrippingForce", 300)[0] and not s.write_param("GrippingForce", "x")[0]
    assert s.write_param("SystemCommand", 130)[0] and s.params["GrippingForce"] == 50


def test_missed_grasp_retry():
    ck, sim, grip, arm, _ = world(); log = []; states = []
    sim.object_present = False                  # first attempt: nothing in the gripper
    def before_close(a): sim.object_present = a > 0   # part is there on the retry
    ok = L.pick_and_place(arm, grip, states.append, (0.5, -0.05, 0.02), (0.35, -0.4, 0.02), log.append,
                          {"before_close": before_close})
    assert ok and any("missed grasp" in m for m in log)
    assert "LIFT" not in states[:states.index("RECOVER")], "must not lift after a missed grasp"
    assert states[-1] == "RETREAT" and sim.status()["GripperOpen"] == 1


def test_drop_in_transit():
    ck, sim, grip, arm, _ = world(); log = []; n = {"steps": 0}
    def on_lift(a):  # part falls out 6 steps into the carry on attempt 0
        if a == 0: sim.object_present = False
    def before_close(a): sim.object_present = True
    ok = L.pick_and_place(arm, grip, lambda s: None, (0.5, -0.05, 0.02), (0.35, -0.4, 0.02), log.append,
                          {"before_close": before_close, "on_lift": on_lift})
    assert ok and any("part lost" in m for m in log)


def test_gives_up():
    ck, sim, grip, arm, _ = world(); sim.object_present = False; log = []
    assert not L.pick_and_place(arm, grip, lambda s: None, (0.5, -0.05, 0.02), (0.35, -0.4, 0.02), log.append)
    assert sum("missed grasp" in m for m in log) == 2 and "giving up" in log[-1]


def test_filter():
    arm = SimArm(sleep=lambda s: None)
    dets = [dict(id=1, valid=True, confidence=0.95, p=(0.5, -0.05, 0.02)),
            dict(id=2, valid=True, confidence=0.30, p=(0.5, 0.1, 0.02)),
            dict(id=3, valid=False, confidence=0.99, p=(0.5, 0.2, 0.02)),
            dict(id=4, valid=True, confidence=0.9, p=(1.0, 0.0, 0.02)),
            dict(id=5, valid=True, confidence=0.9, p=(0.05, 0.0, 0.02))]
    out = L.filter_detections(dets, lambda d: d["p"], arm, log=lambda m: None)
    assert [x[1] for x in out] == [(0.5, -0.05, 0.02)]
    assert not reachable((1.0, 0, 0.02)) and reachable((0.5, -0.05, 0.02))


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn(); print("ok  ", name)
