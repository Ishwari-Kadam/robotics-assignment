# UR5e pick-and-place with an IODD-driven gripper (ROS 2 Lyrical, MQTT, Docker)

ROS 2 **Lyrical Luth** (`ros:lyrical-ros-base`, Ubuntu 26.04). Three nodes in one container, plus a mosquitto broker and an optional web dashboard.

## Run (one command)
```bash
docker build -t pnp . && docker run --rm -it --init -p 8080:8080 -p 9001:9001 pnp
# or: docker compose up --build          (keeps the dashboard alive: http://localhost:8080)
```
The demo runs 3 pick-and-place cycles, prints the log, and exits (0 = all cycles succeeded). `Ctrl+C` stops the broker and all nodes cleanly (`run.sh` traps INT/TERM, sends SIGTERM to every child, escalates to SIGKILL after 3 s). `HOLD=1` keeps everything running after the demo.

Offline unit tests (no ROS or broker needed): `docker run --rm --entrypoint python3 pnp /app/tests/test_core.py`

## Architecture
```
vision_publisher_node --/vision/detections (JSON String) + static TF base_link->camera_link--> pick_place_node
pick_place_node --MQTT gripper/pd/out/set--> mosquitto <--MQTT gripper/pd/in-- gripper_iodd_node (parses the IODD)
pick_place_node --/joint_states + TF base_link->tool0--> (ROS side; simulated UR5e)
```
| file | role |
|---|---|
| `src/iodd.py` | parses `TwoGrip-TG200-IODD1.1.xml`: bit offsets, subindexes, parameter index/access/default/width |
| `src/gripper_core.py` | gripper behaviour model (ROS-free) + MQTT bridge |
| `src/gripper_iodd_node.py` | ROS 2 node wrapping the bridge (50 Hz) |
| `src/vision_publisher_node.py` | simulated camera: good + deliberately bad candidates, static TF |
| `src/pick_place_node.py` | orchestrator node (TF transform, filtering, motion, MQTT) |
| `src/pnp_logic.py` | filtering + the Home→…→Retreat sequence and recovery (ROS-free, unit-tested) |
| `src/ur5e.py` | UR5e DH forward kinematics + numeric IK (the simulated arm) |
| `src/gripper_client.py`, `src/common.py` | MQTT client helpers |
| `web/index.html` | bonus dashboard |

**Additional files / dependencies and why:** no extra data files. Packages beyond the ROS base image: `mosquitto` (required broker), `python3-paho-mqtt` (MQTT client), `python3-numpy` (UR5e kinematics), `ros-lyrical-tf2-geometry-msgs` (PoseStamped transforms through TF). The dashboard loads `mqtt.js` from jsDelivr in the *browser* (nothing is added to the image).

## IODD → MQTT mapping (nothing hard-coded)
Everything below is read from the XML at startup (`gripper/info` publishes what was parsed):

| ProcessDataOut (subindex, bit) | ProcessDataIn (subindex, bit) |
|---|---|
| CmdClose (1, 0) · CmdOpen (2, 1) | PartGripped (1, 0) · GripperOpen (2, 1) · GripperClosed (3, 2) |

Parameters: `GrippingForce` idx 64 `rw` default 50 (UInt8) · `CycleCounter` idx 65 `ro` (UInt32). The `SystemCommand` value that restores factory defaults (130, from the XML button) is also supported; the IODD only *references* that standard variable, so its IO-Link standard index (2) is the single constant in code.

## MQTT topics (JSON unless noted)
| topic | dir | payload |
|---|---|---|
| `gripper/pd/out/set` | → | `{"CmdClose":1,"CmdOpen":0}` (merged onto current bits) or a raw integer |
| `gripper/pd/out` | ← retained | accepted command bits + `raw` |
| `gripper/pd/in` | ← retained | `{"PartGripped":0,"GripperOpen":1,"GripperClosed":0,"raw":2}` (on change + every 0.5 s) |
| `gripper/param/<name or index>/set` | → | plain integer, e.g. topic `gripper/param/64/set`, payload `80` |
| `gripper/param/<name>` | ← retained | current value (plain text) |
| `gripper/param/result` | ← | `{"param":"65","ok":false,"error":"CycleCounter is read-only (ro)"}` |
| `gripper/events` | ← | `{"type":"conflict","msg":"..."}` |
| `gripper/sim/object_present` | → | `1`/`0` test hook: part between the fingers? |
| `pickplace/state`, `pickplace/log` | ← | orchestrator state (retained) / log lines |

## Behaviour and design choices
* **Conflicting commands** (`CmdClose=1` and `CmdOpen=1`): rejected, the previous command keeps running, a `conflict` event is published.
* **Settling**: a full stroke takes `travel_s` (1 s). While moving, all three status bits are 0; `GripperOpen`/`GripperClosed` assert only when travel ends.
* **Part / miss semantics** (my interpretation, the IODD does not define it): a part stops the fingers at 60 % stroke; the close then completes with `GripperClosed=1, PartGripped=1`. With no part the fingers reach 100 % → `GripperClosed=1, PartGripped=0` = **missed grasp**. `CycleCounter` increments on each completed close.
* **Access rights**: writes to `ro` parameters, unknown parameters, non-integers and values outside the datatype width are rejected with a `gripper/param/result`.
* **Vision filtering** (`pnp_logic.filter_detections`): drop `valid=false`, confidence < 0.6, TF failures, and targets outside the arm's reach (radius 0.20–0.85 m from the base **and** an IK solution for both the grasp and pre-grasp poses). Poses are transformed `camera_link → base_link` with `tf2` *before* any motion planning. Detections are JSON in `std_msgs/String` to avoid a custom message package.
* **Sequence**: Home → Pre-Grasp → Grasp → Close → Verify Grip → Lift → Place → Open → Retreat.
* **Recovery at any point**: besides the Verify check, a guard runs on *every motion step* while carrying; if `PartGripped` drops (anywhere on the path, any location) the move is aborted, the gripper opens, the arm backs off upward, the event is logged, and the cycle is retried (1 retry). A close/open timeout is handled the same way.
* **The UR5e** is simulated kinematically: real UR5e DH parameters, numeric damped-least-squares IK (tool pointing down), joint-space smoothstep moves, published as `/joint_states` and TF `base_link→tool0`. There is no physics, collision checking or MoveIt (kept small on purpose); a URDF/`robot_state_publisher` could be added for RViz.
* No ROS package/colcon build: the nodes are plain `rclpy` scripts started by `run.sh` (smaller image, one-step build).

## How the edge cases were tested / how to verify a successful run
Demo fault injection (cycle 1: missed grasp, cycle 2: clean, cycle 3: part dropped mid-lift). Expected log:
```
cycle 1: picking detection at base (0.5, -0.05, 0.02) ...   reject detection 2: low confidence 0.31 / 3: valid=false / 4,5: out of reach
ABORT: missed grasp: GripperClosed=1 but PartGripped=0  ->  [RECOVER] -> retrying (1/1) -> ... RETREAT -> cycle 1 OK
cycle 2 OK
ABORT: part lost while carrying (PartGripped=0)         ->  [RECOVER] -> retrying (1/1) -> ... -> cycle 3 OK
>>> demo finished (exit code 0)   /   demo finished: 3/3 cycles succeeded
```
Manual checks (broker on :1883, e.g. `mosquitto_sub -t 'gripper/#' -v` in one shell):
```bash
mosquitto_pub -t gripper/pd/out/set -m '{"CmdClose":1,"CmdOpen":1}'   # -> gripper/events "conflict"
mosquitto_pub -t gripper/param/65/set -m 7                            # -> result ok:false read-only
mosquitto_pub -t gripper/param/64/set -m 80                           # -> result ok:true, gripper/param/GrippingForce = 80
mosquitto_pub -t gripper/pd/out/set -m '{"CmdClose":1,"CmdOpen":0}'   # bits stay 0 ~1 s, then Closed=1
```
`tests/test_core.py` covers the IODD mapping, conflict, settling, access rights, miss→retry, drop-in-transit, give-up-after-retry and filtering.

## Git push history
`git log --date=iso --pretty='%h | %ad | %s' > push_history.txt` (regenerated before the final push).
