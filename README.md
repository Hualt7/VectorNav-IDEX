# VectorNav: autonomous Ackermann robot (ROBO 304, Khalifa University)

Team VectorNav's robot from the ROBO 304 Design of Robotic Systems Lab, Khalifa University, Fall 2026. It maps a room, finds where it is on the map, plans its own path to a goal and drives there on its own, stopping for obstacles on the way. To be shown on the Khalifa University stand at IDEX 2027 (ADNEC, Abu Dhabi).

![VectorNav robot](photos/2026-10-22_robot_whole_3q_view.jpg)

## Final demo

On Mon 7 Dec 2026 the robot drove the lab course on its own and reached the target in the passage in 2 min 12 s. Two runs from that day are in [`videos/`](videos/) (sound removed).

## The robot

- Base: Hiwonder MentorPi A1 with Ackermann (car-like) steering
- Computer: NVIDIA Jetson Orin Nano
- Sensors: MS200K 360° LiDAR, depth camera, and three low ultrasonic sensors on our own 3D-printed mount, read by an Arduino
- Our own printed top chassis for the Jetson, LiDAR and camera

## The software (ROS 2 package `vectornav_m4`, v3.2)

All of this is our own code, in [`code/vectornav_m4`](code/vectornav_m4):

- **Planning:** our own Hybrid A* planner with Dubins paths for the car-like steering
- **Driving:** a pure pursuit path follower
- **Localisation:** on a saved map of the room
- **Safety:** a LiDAR watch that replans around new obstacles, a depth-camera stop, and low ultrasonic sensors that stop the robot and mark obstacles the LiDAR can't see
- **Target:** finds the red marker and stops at it
- An arbiter that decides, many times a second, whether the robot may move
- 687 offline tests

The change notes for v3.2 are in [`code/vectornav_m4/CHANGES_v3.2.md`](code/vectornav_m4/CHANGES_v3.2.md).

## Photos

Photos of the robot and its printed Jetson plate (backgrounds removed), and of the test course in the lab, are in [`photos/`](photos/).

## Team

Husain Altelly, Ibrahim Alhammadi, Ahmed Alteneiji, Obaid Alaleeli

## Credits

The robot base and its stock software are by Hiwonder. Their software and system image are not included in this repo.
