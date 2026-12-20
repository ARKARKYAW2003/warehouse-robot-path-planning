# Warehouse Robot Path Planning: A* vs Dijkstra vs RRT* on a Real Robot

A small 2WD warehouse robot that plans its own route through shelves and then drives it on a real taped floor. An overhead camera tracks it with ArUco markers, ROS 2 plans the path and runs pure pursuit, and an Arduino holds each wheel's speed with a PID loop.

I used it to compare three path planners on the same robot, with the same controller, on two maps: **24 real runs, all of them finished**.

<p align="center">
  <img src="media/demo_map2_astar.gif" width="640" alt="A* run on the 17-box map, 4x speed">
  <br><em>A* run on map 2 (17 boxes, 37 cm aisles), 4× speed. The live battery panel is in the top-right corner.</em>
</p>

**Full demo videos:** [Google Drive folder](https://drive.google.com/drive/folders/1eC-evN0PA05rqt8nv6AQzsI_oJEpJm-S)

> Course project for **Motor Control (ISE3135), Inha University**, Team A, Fall 2026.

---

## Results

### Map 2: 17 boxes, 37 cm aisles (6 official runs, 6 Dec 2026)

| Planner | Total order time | Planning time | Mean tracking error | Search effort |
|---|---:|---:|---:|---:|
| **A\*** | **88.1 s** | **0.29 s** | **2.5 cm** | 10,280 cells |
| Dijkstra | 88.6 s | 0.82 s | 2.8 cm | 35,583 cells |
| RRT\* | 123.0 s | 36 s | 3.1 cm | 4,219 samples |

<p align="center"><img src="docs/figures/fig2_time_planning_cells.png" width="720" alt="Time, planning and search effort per planner"></p>

- Driving time is about 87.5 s for every planner. **All of the difference comes from planning.**
- RRT\* plans about **125× slower** than A\*. Dijkstra expands **3.5× more cells** than A\* for the same optimal path.
- 6 of 6 runs reached every pick point.

### Map 1: 8 shelves, static and surprise pallet (18 runs, 29 Nov 2026)

| Scenario | Planner | Path | Planning | Error |
|---|---|---:|---:|---:|
| Static | A\* | 4.20 m | 0.15 s | 1.6 cm |
| Static | Dijkstra | 4.21 m | 0.46 s | 1.5 cm |
| Static | RRT\* | 4.30 m | 24.3 s | 1.5 cm |
| Pallet | A\* | 5.49 m | 0.24 s | 1.5 cm |
| Pallet | Dijkstra | 5.52 m | 0.42 s | 1.3 cm |
| Pallet | RRT\* | 5.61 m | 20.8 s | 1.4 cm |

- A\* checks **65% fewer cells** than Dijkstra. All 7 pallet runs found the 1.3 m detour.
- Steering v2 (pose smoothing, lower heading gain, turn-rate limit) cut steering flips from **133 to about 1 per run**.

<p align="center">
  <img src="media/demo_map1_static.gif" width="560" alt="Map 1 static run">
  <br><em>Map 1, static runs, 3× speed.</em>
</p>

**Conclusion:** A\* is the best fit for a real-time warehouse robot. It finds the same shortest path as Dijkstra, does much less work, and plans in under a third of a second.

---

## How it works

```
 Overhead webcam ──► aruco_tracker.py (Windows) ──TCP 5006──► robot_pose_node.py ──► /robot_pose
   (ArUco: corners 1-4, robot 0, ~8 fps)                                                 │
                                                                                         ▼
                        planners.py  (A* / Dijkstra / RRT*, 1 cm grid, 18 cm inflation)
                                                                                         │
                                                                                         ▼
                path_follower_node.py  (camera + odometry fusion, pure pursuit 18 cm look-ahead, 20 Hz)
                                                                                         │ /cmd_vel
                                                                                         ▼
 robot_bridge_node.py ──TCP 5005──► bt_bridge.py (Windows) ──HC-05 Bluetooth 57600──► Arduino Uno
                                                                                         │
                                          wheel_pid.ino: wheel speed PID (20 Hz), LM393 encoders, L298N
```

It's a **cascaded control** design. The outer loop (pure pursuit) decides each wheel's target speed, and the inner loop (Arduino PID) makes each wheel hit that speed, even as the battery voltage sags.

### Why the camera?

In simulation, odometry alone reached the goal **0 of 27 times** (about 1.3 m off at the end, from wheel slip). With the camera fused in, it reached the goal **27 of 27 times** with about 4.5 cm end error.

---

## Hardware

<p align="center">
  <img src="docs/photos/robot.jpg" width="380" alt="The robot">
  <img src="docs/photos/map_setup.jpg" width="380" alt="Taped warehouse floor">
</p>

| Part | Use |
|---|---|
| 2WD robot kit (24 cm wide) | Chassis, 2 DC gear motors |
| Arduino Uno | Wheel speed PID, encoder reading, battery reading |
| L298N motor driver | ENA D5, ENB D6, IN1–IN4 D7–D10 |
| LM393 slot encoders | Wheel speed feedback on D2 / D3 (interrupts) |
| HC-05 Bluetooth | Laptop link at 57600 baud |
| 6×AA pack | Motor power (the first runs used 4×AA, which stalled under load) |
| Voltage divider on A0 | Battery voltage logging (10 kΩ / 1 kΩ / 1 kΩ, ×6 scale) |
| USB webcam on a tripod | Overhead tracking |
| ArUco markers (DICT_4X4_50) | IDs 1–4 on the floor corners, ID 0 on the robot roof |

Floor: 2.23 × 1.69 m of taped floor. Box positions for both maps are in [`docs/Team_A_Map_Build_Guide.pdf`](docs/Team_A_Map_Build_Guide.pdf).

---

## Repository layout

```
arduino/wheel_pid/   Arduino firmware: wheel PID, encoders, battery reading
camera/              calibrate.py, aruco_tracker.py (Windows), robot_pose_node.py (ROS 2)
bridge/              bt_bridge.py (Windows, Bluetooth <-> TCP), robot_bridge_node.py (ROS 2)
planning/            planners, maps, path follower, simulation and result scripts
sim/                 simulation layouts and results
data/                every real run log (track, legs, wheels/battery CSVs) + Excel summary
docs/                figures, photos, map build guide, final presentation
media/               demo GIFs
```

## Running it

The setup I used was a Windows laptop with WSL2 (Ubuntu, ROS 2 Jazzy). The camera and Bluetooth run on Windows; the ROS 2 nodes run in WSL. `192.168.64.1` is the Windows host IP as seen from WSL; check yours with `ip route show | grep -i default | awk '{print $3}'`.

```bash
pip install -r requirements.txt
```

1. **Flash the robot:** upload `arduino/wheel_pid/wheel_pid.ino` with the Arduino IDE.
2. **Calibrate the camera once** (Windows, 9×6 checkerboard, 25 mm squares): `cd camera`, then `python calibrate.py`. This writes `camera.yaml` in that folder.
3. **Windows terminal A** (Bluetooth bridge): `python bridge/bt_bridge.py`
4. **Windows terminal B** (camera tracker, from the `camera` folder so it finds `camera.yaml`): `python aruco_tracker.py`
5. **WSL terminals**:

```bash
source /opt/ros/jazzy/setup.bash
python3 bridge/robot_bridge_node.py --ros-args -p host:=192.168.64.1 -p wheel_base:=0.13
python3 camera/robot_pose_node.py   --ros-args -p host:=192.168.64.1

cd planning
python3 path_follower_node.py --ros-args -p planner:=astar                    # map 1
python3 path_follower_node.py --ros-args -p planner:=rrt -p pallet:=true      # map 1 + pallet
python3 path_follower_node.py --ros-args -p planner:=dijkstra -p map:=custom  # map 2
python3 path_follower_node.py --ros-args -p planner:=astar -p dry_run:=true   # plan only, robot doesn't move
```

Each run saves its track, leg times and wheel/battery data to `planning/runs/`. `planning/make_results.py` builds the Excel summary from those logs.

**Simulation only (no robot):** `python3 planning/plan_compare.py` compares the three planners on the maps in `sim/`.

---

## Team and my role

Team A, Motor Control (ISE3135), Inha University, Prof. Pruthvi Loy Serrao.

**Arkar Kyaw (me):** I led the simulation, robot setup, experiments and data, and the demo videos. I also worked on the Session 1 slides, data collection, and the final presentation.

Teammates: Thierry Carla Lea, Tumenjargal Tserendemberel, Puig Garcia Pau, Ilhomov Mansur, Ni Vitaliy and Rakhimjonova Zulayho, who led the weekly session presentations (problem statement, literature review, theory, circuits and code, results) and helped with the robot setup.

## License

MIT. See [LICENSE](LICENSE).
