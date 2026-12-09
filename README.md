# CS 4023 Major Project: Robot Tour Guide

A hybrid tour guide robot for the TurtleBot 4 in REPF B4, built with ROS 2 Jazzy
for CS 4023 (Intro to Intelligent Robotics) at the University of Oklahoma.

Authors: Zoe Gillespie, Nolen Jackson, Emilio Tapia

A tour manager plans the tour and sends each stop to Nav2, a reactive controller
keeps the safety behaviors (bump halt, keyboard override, escape, avoidance), and
ArUco markers help the robot localize. A small web interface lets the user pick
tour, guide or summon mode. See the project report for the design, results and
limitations.

## Requirements

- ROS 2 Jazzy
- TurtleBot 4 packages (`turtlebot4_navigation`, `turtlebot4_viz`) and Nav2
- Python packages: OpenCV (with ArUco support), NumPy, PyYAML
- A TurtleBot 4 on the same ROS 2 network as your computer

## Build and run

These steps are for the CS lab machines at OU with a lab TurtleBot 4.

**1. Prepare the TurtleBot.** SSH into the robot and check its topics:

```bash
ssh student@<turtle>.cs.nor.ou.edu     # password: student
turtlebot4-daemon-restart
ros2 topic list
```

Confirm `/scan` and `/oakd/rgb/preview/camera_info` are in the list. If they are
missing, restart the daemon and check again. If they still don't appear, pick
another TurtleBot.

**2. Build the workspace** in a new terminal:

```bash
cd CS4023-Robotics-Major-Project
colcon build --packages-select tourbot --symlink-install
source install/setup.bash
```

**3. Connect to the robot.** Place the robot where the tour should start, then run
`robot-setup.sh`, enter the robot's name, and copy/paste the lines it prints.
Run `ros2 topic list` and confirm the same topics from step 1 appear.

**4. Launch:**

```bash
ros2 launch tourbot tourbot.launch.py
```

This starts localization, RViz, Nav2, the controller and the web interface. Nav2
is ready about 16 s after launch. A browser opens at http://localhost:8000. Pick
a mode and press the start button.

**Optional keyboard override** (in a new terminal, first do step 3):

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard \
  --ros-args -r cmd_vel:=/teleop_cmd_vel -p stamped:=true
```

Use the keys shown in that terminal to take control of the robot.

See the project report for the launch file in detail, including the order and
delays of what it starts.

## Repository layout

| Path | Contents |
|---|---|
| `TourBot_Code/tourbot` | Python nodes: `tour_manager.py`, `controller.py`, `tag_localizer.py`, `ui_server.py` |
| `TourBot_Code/launch/` | Launch files (`tourbot.launch.py` is the one to use) |
| `TourBot_Code/config/` | Nav2 and localization parameters, behavior tree, `tour_stops.yaml` |
| `TourBot_Code/maps/` | Saved map of REPF B4 |
| `results/` | CSV logs from the 10 recorded tours |

## Notes

- Edit `config/tour_stops.yaml` to change stops or marker positions.