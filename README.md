# PincherX-100 hand control

Control a PincherX-100 arm with your hand using a Mac webcam (MediaPipe), ROS 2 Humble in Docker, and the Interbotix X-Series driver.

- `Docker - MultiArch/` - ROS 2 Humble + Interbotix container (see its README). Scripts that run in the container are in `me5250_ws/`.
- `mac_hand_tracker.py` - webcam + MediaPipe hand tracker with an on-screen tutorial; streams hand data on `127.0.0.1:5600`.
- `mac_serial_bridge.py` - exposes the U2D2 serial port to the container over localhost TCP (Docker on macOS cannot pass USB through).
- `me5250_ws/px100_joint_follow.py` - direct 4-joint hand control (waist, shoulder, elbow, wrist, plus gripper). See `hand_control_tutorial.md`.
- `hand_depth.py`, `hand_depth_demo.py`, `test_hand_depth.py` - monocular hand-depth estimate.
- `framerate_improvements.md` - measurements and ideas for lowering lag.

This moves a real robot arm. Keep the area clear and be ready to cut power. Setup notes: the arm driver must run at a low joint-state rate (20 Hz) over the bridge, and the serial relay should be restarted before every driver start.
