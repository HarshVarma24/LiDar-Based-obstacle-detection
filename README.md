# LiDAR Obstacle Detection for TurtleBot3

Developed a real-time obstacle detection and safe-stop system for a TurtleBot3 Burger using ROS 2 Jazzy, Python, and Gazebo Harmonic.

- Processed 360-ray LiDAR scans and monitored a configurable ±15° forward field to identify nearby obstacles.
- Implemented 0.55 m stop and 0.65 m resume thresholds with hysteresis to prevent repeated start-stop behavior around the boundary.
- Added a scan watchdog that commands a stop when LiDAR data is missing, plus zero-velocity commands during node shutdown.
- Published velocity commands through ROS 2 topics and integrated the detector with Gazebo simulation and RViz2 visualization.
- Tuned the front-sector width to avoid false detections from nearby pillars while retaining coverage of an obstacle in the robot's path.

**Technologies:** Python, ROS 2 Jazzy (`rclpy`), TurtleBot3 Burger, LiDAR (`LaserScan`), Gazebo Harmonic, RViz2.
