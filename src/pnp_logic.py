"""Pick-and-place logic, independent of ROS/MQTT so it can be unit-tested.
arm:  .move(target, guard=None), .tcp, .reachable(xyz)
grip: .open() / .close() -> bool (blocks until the status bit is set or times out), .part_gripped() -> bool"""
HOVER, LIFT = 0.12, 0.15  # pre-grasp height above part, carry height (m)


class Abort(Exception):
    pass


def up(p, h):
    return (p[0], p[1], p[2] + h)


def filter_detections(dets, to_base, arm, min_conf=0.6, log=print):
    """Drop invalid / low-confidence / unreachable detections; return [(confidence, xyz_in_base)]."""
    keep = []
    for d in dets:
        why = None
        if not d.get("valid", False):
            why = "valid=false"
        elif d.get("confidence", 0) < min_conf:
            why = f"low confidence {d.get('confidence')}"
        else:
            try:
                xyz = to_base(d)
            except Exception as e:  # TF not available etc.
                why = f"TF failed ({e})"
            else:
                if not (arm.reachable(xyz) and arm.reachable(up(xyz, HOVER))):
                    why = f"out of reach at base {tuple(round(v, 2) for v in xyz)}"
        if why:
            log(f"reject detection {d.get('id')}: {why}")
        else:
            keep.append((d["confidence"], xyz))
    return sorted(keep, reverse=True)


def run_cycle(arm, grip, state, pick, place, log, hooks, attempt):
    """Home -> Pre-Grasp -> Grasp -> Close -> Verify -> Lift -> Place -> Open -> Retreat."""
    def guard():  # runs on every motion step while carrying: works at any point of the path
        if not grip.part_gripped():
            raise Abort("part lost while carrying (PartGripped=0)")
    try:
        state("HOME"); arm.move("home")
        if not grip.open():
            raise Abort("gripper did not open")
        state("PRE_GRASP"); arm.move(up(pick, HOVER))
        state("GRASP"); arm.move(pick)
        hooks.get("before_close", lambda a: None)(attempt)
        state("CLOSE")
        if not grip.close():
            raise Abort("gripper did not report closed (timeout / rejected)")
        state("VERIFY")
        if not grip.part_gripped():
            raise Abort("missed grasp: GripperClosed=1 but PartGripped=0")
        state("LIFT"); hooks.get("on_lift", lambda a: None)(attempt)
        arm.move(up(pick, LIFT), guard)
        state("PLACE"); arm.move(up(place, LIFT), guard); arm.move(place, guard)
        state("OPEN")
        if not grip.open():
            raise Abort("gripper did not open at place")
        state("RETREAT"); arm.move(up(place, LIFT))
        return True
    except Abort as e:
        log(f"ABORT: {e}")
        state("RECOVER")
        grip.open()                       # never carry an empty gripper on
        arm.move(up(arm.tcp, 0.10))       # back off upwards from wherever we are
        return False


def pick_and_place(arm, grip, state, pick, place, log, hooks=None, retries=1):
    for attempt in range(retries + 1):
        if run_cycle(arm, grip, state, pick, place, log, hooks or {}, attempt):
            return True
        log(f"retrying ({attempt + 1}/{retries})" if attempt < retries else "giving up after retries")
    return False
