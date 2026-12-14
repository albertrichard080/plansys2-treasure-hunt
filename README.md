# Treasure hunt with PlanSys2

Experimental Robotics Laboratory, assignment 2.

The robot of the `erl1` package looks for a treasure in `treasure_world`. At the start it only
knows that there is a clue in A. Every marker it reads gives it new information (where other
clues are, where the key is, where the treasure is) and the plan is built step by step with
PlanSys2: when the treasure cannot be planned for yet, the robot reads the clues it knows about,
updates the knowledge base and tries again.

Everything is in one ROS 2 package, `treasure_hunter` (Python). It uses the oracle and the
locations of the course package `treasure_hunt_assignment2` and the simulation of `erl1`. The
same code runs on a ROSbot in the lab.

## Contents

```
treasure_hunter/
├── treasure_hunter/
│   ├── mission_controller.py   the planning loop (problem expert, planner, executor)
│   ├── hunt_actions.py         process with the five action executors
│   ├── move_to.py              move_to: roadmap + go-to-point controller
│   ├── search_marker.py        search_marker: turn until a marker is found, centre it
│   ├── oracle_actions.py       read_clue, pick_key, claim_treasure
│   ├── knowledge.py            oracle answer -> PDDL facts
│   ├── robot.py                odometry, camera, lidar and velocity commands
│   ├── aruco.py                ArUco detection (OpenCV 4.5 and newer)
│   ├── geometry.py             roadmap, shortest path, small helpers
│   └── signals.py              Ctrl+C handling
├── pddl/treasure_domain.pddl   the domain (reference domain with one change, see below)
├── config/
│   ├── plansys2.yaml               POPF as planner
│   ├── treasure_world_roadmap.yaml extra waypoints around the walls of treasure_world
│   ├── lab_locations.yaml          locations for the real ROSbot (to measure in the lab)
│   └── example_hunts/              other clues.yaml files used to test the approach
├── launch/
│   ├── treasure_hunt_sim.launch.py    simulation + oracle + PlanSys2 + actions + controller
│   ├── treasure_hunt_rosbot.launch.py the same on a ROSbot
│   └── hunt.launch.py                 everything except the robot (included by the two above)
└── test/                       unit tests (pytest)
```

## Architecture

```mermaid
flowchart LR
    MC[mission_controller] -- "goal, plan, execute" --> PS
    subgraph PS[plansys2_node]
        DE[domain expert] --- PE[problem expert]
        PL[planner: POPF] --- EX[executor]
    end
    EX -- "actions_hub" --> HA
    subgraph HA[hunt_actions]
        MT[move_to] --- SM[search_marker]
        RC[read_clue] --- PK[pick_key] --- CT[claim_treasure]
        RI[robot_interface]
    end
    RC -- "new facts" --> PE
    RC & PK & CT -- "/get_clue" --> OR[oracle]
    RI -- "/cmd_vel" --> R[Gazebo or ROSbot]
    R -- "odometry, camera, scan" --> RI
```

| Node | Package | What it does |
|---|---|---|
| `plansys2_node` | plansys2_bringup | domain expert, problem expert, planner (POPF) and executor in one process |
| `oracle` | treasure_hunt | service `/get_clue`, the clues of `clues.yaml` |
| `hunt_actions` | treasure_hunter | `robot_interface` and the five action executors |
| `mission_controller` | treasure_hunter | builds the goals, asks for plans and executes them |

The five executors run in the same process because they share the robot: one subscriber for
odometry, camera and lidar, one publisher for the velocity, and the ID of the marker found by
`search_marker` is what `read_clue`, `pick_key` and `claim_treasure` send to the oracle.

| Topic / service | Type | |
|---|---|---|
| `/odometry/filtered` | nav_msgs/Odometry | in, output of the EKF of erl1 |
| `/camera/image` | sensor_msgs/Image | in, markers are detected on every frame |
| `/scan` | sensor_msgs/LaserScan | in, the robot waits if something is closer than 0.45 m in front |
| `/cmd_vel` | geometry_msgs/Twist | out, with acceleration limits |
| `/marker_image` | sensor_msgs/Image | out, the camera image with a circle and the ID when a marker is found |
| `/treasure_hunter/pose` | geometry_msgs/PoseStamped | out, pose in the frame of `locations.yaml` |
| `/get_clue` | treasure_hunt_interfaces/GetClue | called by read_clue, pick_key, claim_treasure |

`spawn_assignment2.launch.py` does not bridge the lidar, so `treasure_hunt_sim.launch.py` starts a
`ros_gz_bridge` for `/scan` as well.

## The mission loop

`mission_controller` follows the strategy of the slides:

```
initial state: (robot_at rosbot start) (robot_free rosbot) (target a)
loop:
    plan (treasure_found)
    if there is a plan: execute it, done
    unread = { l | (target l) and not (clue_read l) }
    if unread is empty: the hunt cannot be completed
    plan and execute (and (clue_read l) ...) for every l in unread
```

The goal `(treasure_found)` is always tried first, so the robot never explores more than needed.
`read_clue` changes the knowledge base while the exploration plan runs, and the next round sees
the new facts. The instances (`rosbot` and the locations) are read from `locations.yaml`, so
nothing about the hunt is written in the code.

If an action fails (marker not found, path blocked, wrong marker) the plan stops. The controller
then makes the knowledge base consistent again: `(robot_free rosbot)` back, every
`(marker_in_view ...)` removed so that the marker is searched again, and if a `move_to` stopped
half way, `(robot_at rosbot l)` with `l` the location closest to the robot. After that it plans
again, at most three times.

## PDDL domain

`pddl/treasure_domain.pddl` is the reference domain of the course with one change:
`search_marker` does not have the condition `(at start (target ?l))` any more.

The reference domain makes POPF crash. Running the planner on it with the initial state above:

```
$ ros2 run popf popf treasure_domain.pddl problem.pddl
Constructing lookup tables: [10%]
Segmentation fault (core dumped)
```

The reason: no action of the domain adds `(target ?l)` (the executor of `read_clue` does), so for
POPF `target` is a static predicate, and `(marker_in_view rosbot start)`, or the marker of a
location that is not a target yet, can never become true. `move_to` deletes
`(marker_in_view ?r ?from)`, and POPF (ros-humble-popf 1.0.1) segfaults when an action deletes a
fact like that. With all the locations targets it plans without problems, which is how we found
it. Without the condition on `search_marker` every `marker_in_view` fact is reachable and the
crash is gone.

The plans are the same as expected: a marker is only searched where `read_clue` (goals only ask
for targets), `pick_key` (needs `key_at`) or `claim_treasure` (needs `treasure_at`) need it. We
also tried to keep the condition and replace the deletion with a new predicate, but then
`marker_in_view` stays true after leaving a location and POPF went to look at the treasure marker
before getting the key, so we kept the smaller change.

| Action | What the robot does | Executor |
|---|---|---|
| `move_to ?r ?from ?to` | drives along the shortest route of the roadmap | `move_to.py` |
| `search_marker ?r ?l` | turns in place until a marker is seen in 3 frames in a row, centres it, stores its ID for `?l` | `search_marker.py` |
| `read_clue ?r ?l` | asks the oracle with the stored ID, adds the new facts | `oracle_actions.py` |
| `pick_key ?r ?l` | asks the oracle, succeeds if `key_here` | `oracle_actions.py` |
| `claim_treasure ?r ?l` | asks the oracle, succeeds if `treasure_here` | `oracle_actions.py` |

## Knowledge base updates

`read_clue` calls `/get_clue` with the ID found by `search_marker`. If the oracle says that the
marker belongs to another location the action fails and that ID is skipped by the next search.
Otherwise the answer becomes facts (`knowledge.py`), added through the problem expert:

| Oracle answer | Facts added |
|---|---|
| `clue_locations = [C]` | `(target c)` |
| `key_location = B` | `(key_at b) (target b)` |
| `treasure_location = D` | `(treasure_at d) (target d)` |
| `key_here = true` at location `l` | `(key_at l)` |
| `treasure_here = true` at location `l` | `(treasure_at l)` |

The last two rows are not in the slides. Without them a hunt where a marker only says "the key is
here" could not be completed (see `config/example_hunts/key_in_a.yaml`). Locations are lower case
in PDDL. A location that is not in `locations.yaml` is reported and skipped.

## Navigation and marker search

The locations are known (`locations.yaml`) and the walls of `treasure_world` do not change, so
we did not use Nav2: `move_to` is a go-to-point controller on the odometry. Most straight lines
between locations cross a wall (B to D, start to B, A to B, ...), so
`config/treasure_world_roadmap.yaml` adds four waypoints around the central walls and lists the
segments the robot may use; Dijkstra gives the shortest route. Every segment stays more than
1 m away from the walls, 1.3 m at the closest (checked by `test/test_roadmap.py`). Without a roadmap file every pair
of locations is joined directly, which is what we use on the open floor of the lab.

The pose comes from `/odometry/filtered`, expressed in the frame of `locations.yaml`: the robot
starts in `start` with yaw `start_yaw` and the first odometry message is taken as the origin
(on the ROSbot the odometry does not start from zero). The controller turns in place when the
heading error is above 0.5 rad, otherwise it drives at up to 0.4 m/s correcting the heading;
intermediate waypoints are passed within 0.3 m, the last one is reached within 0.15 m. All the
commands go through acceleration limits, so the robot does not jerk.

From each waypoint the marker is not in view, so `search_marker` turns in place (0.5 rad/s,
slower once something is seen), accepts a marker after 3 consecutive frames with the same ID
and at least 12 px of side, then centres it in the image. It fails after a bit more than a full
turn. With the boxes facing the centre of the arena (updated `treasure_world.sdf`) the markers are
about 21 to 25 px wide from the waypoints.

## Example of the generated plans

From a run with the `clues.yaml` of the course (log of `mission_controller`):

```
Initial state: (robot_at rosbot start) (robot_free rosbot) (target a)
Round 1: clues known ['a'], read []
Not enough information yet, exploring: (and (clue_read a))
     0.00: (move_to rosbot start a)  [10]
    10.00: (search_marker rosbot a)  [5]
    15.00: (read_clue rosbot a)  [1]
Clue at a (marker 1): "There is a clue in C."
Round 2: clues known ['a', 'c'], read ['a']
Not enough information yet, exploring: (and (clue_read c))
     0.00: (move_to rosbot a c)  [10]
    10.00: (search_marker rosbot c)  [5]
    15.00: (read_clue rosbot c)  [1]
Clue at c (marker 3): "The treasure is in D, but you need the key: it is in B."
Round 3: clues known ['a', 'b', 'c', 'd'], read ['a', 'c']
The treasure can be reached: executing the final plan
     0.00: (move_to rosbot c b)  [10]
    10.00: (search_marker rosbot b)  [5]
    15.00: (pick_key rosbot b)  [1]
    16.00: (move_to rosbot b d)  [10]
    26.00: (search_marker rosbot d)  [5]
    31.00: (claim_treasure rosbot d)  [1]
Key picked up at b
Treasure claimed at d!
Treasure found! The hunt is over.
```

`move_to c b` is driven as `c -> se -> ne -> b` and `move_to b d` as `b -> ne -> nw -> d`, around
the wall at x = 3. The whole hunt takes about 3 minutes.

With other hunts (`config/example_hunts/`), same code and same roadmap:

| clues file | rounds | final plan |
|---|---|---|
| `treasure_in_b.yaml` (A: clue in D; D: treasure in B, key in C) | read A, read D | `move_to d c, search_marker c, pick_key c, move_to c b, search_marker b, claim_treasure b` |
| `key_in_a.yaml` (A: key here, clue in C; C: treasure in D) | read A, read C | `move_to c a, search_marker a, pick_key a, move_to a d, search_marker d, claim_treasure d` |
| `no_treasure.yaml` (A: clue in C; C: nothing) | read A, read C | none: "the hunt cannot be completed" |

## Build and run

Ubuntu 22.04, ROS 2 Humble, Gazebo Fortress (`ros-humble-ros-gz`).

```bash
sudo apt install ros-humble-plansys2      # PlanSys2 4.0 with POPF and the Python clients

mkdir -p ~/hunt_ws/src && cd ~/hunt_ws/src
git clone https://github.com/CarmineD8/erl1.git
git clone https://github.com/CarmineD8/treasure_hunt_assignment2.git
git clone https://github.com/albertrichard080/plansys2-treasure-hunt.git treasure_hunter
cd ~/hunt_ws
colcon build --symlink-install
source install/setup.bash
export GZ_SIM_RESOURCE_PATH=$GZ_SIM_RESOURCE_PATH:$HOME/hunt_ws/src/erl1/models
```

Everything (Gazebo, RViz, oracle, PlanSys2, actions, controller):

```bash
ros2 launch treasure_hunter treasure_hunt_sim.launch.py
```

With another hunt, for example one of the examples:

```bash
ros2 launch treasure_hunter treasure_hunt_sim.launch.py \
  clues_file:=$(ros2 pkg prefix treasure_hunter)/share/treasure_hunter/config/example_hunts/treasure_in_b.yaml
```

`rviz:=false` starts it without RViz. The marker images can be watched with
`ros2 run rqt_image_view rqt_image_view /marker_image`.

Tests:

```bash
cd ~/hunt_ws/src/treasure_hunter && python3 -m pytest test
```

## Real robot

`treasure_hunt_rosbot.launch.py` starts the same nodes (no simulation) with the topics of a
ROSbot: `/rosbot_N/odometry/filtered`, `/rosbot_N/camera/rgb/image_raw`, `/rosbot_N/scan` and
`/rosbot_N/cmd_vel`. Lower speeds (0.2 m/s, 0.6 rad/s), no roadmap, and the lidar front at pi
(the laser frame of the ROSbot is turned by 180 degrees).

1. Print the markers 1 to 4 (DICT_ARUCO_ORIGINAL) and place them in the lab.
2. Measure the locations and write them in `config/lab_locations.yaml` (or a copy of it): the
   frame is the robot at the start, x forward and y to the left. Each location is a spot about
   1 m from its marker, from which the marker is visible after turning in place, and the floor
   between the locations must be free.
3. Put the robot in `start`, facing +x.
4. On the laptop, with the domain of the robot and the default Fast DDS (no `ROS_LOCALHOST_ONLY`):

```bash
export ROS_DOMAIN_ID=<domain of the robot>
ros2 topic list | grep rosbot_1          # the topics of the robot must be there
ros2 launch treasure_hunter treasure_hunt_rosbot.launch.py robot:=rosbot_1 \
  locations_file:=/path/to/lab_locations.yaml
```

Some things we learned with the ROSbot in assignment 1, already handled here:

- the clock of the robot is not the one of the laptop: nothing compares time stamps of the robot
  with the laptop clock, freshness is measured on arrival;
- the odometry comes at 5 Hz and over Wi-Fi there are gaps of 1 to 2 s, so the robot stops only
  after 2 s without odometry or camera (`sensor_timeout`);
- the OpenCV of ROS Humble is 4.5, without `cv2.aruco.ArucoDetector`: `aruco.py` works with both;
- `image_transport:=compressed` reduces the Wi-Fi traffic (about 30 kB instead of 230 kB a frame).

On Ctrl+C the actions process sends a zero velocity before exiting.

## Video

- Simulation: to be added
- ROSbot: to be added

## Notes

- POPF is not optimal in general; with the hunts above it always found the shortest plans.
- The localisation is odometry only. In the simulation it is accurate enough over the whole hunt
  (the markers are always found from the waypoints); on a long run on the ROSbot the error grows
  and the lab locations should be close to each other.
- The roadmap is specific to `treasure_world.sdf`; another world needs another roadmap file (or
  none, on an open floor).
