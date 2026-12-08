# PX100 hand control: one hand motion per joint

Run: tracker on the Mac (`.venv-bridge/bin/python mac_hand_tracker.py`), arm driver in the container, then `python3 px100_joint_follow.py` in `/root/me5250_ws`.

| Joint | What it does | Your hand |
|---|---|---|
| 1 Waist | turns the arm sideways | move hand left / right |
| 2 Shoulder | leans the arm forward / back (reaching) | hand down = lean forward, hand up = lean back |
| 3 Elbow | stretches out / folds in | hand near the camera = stretch, far = fold (press N near, F far to calibrate) |
| 4 Wrist | tilts the gripper | turn your hand about a vertical axis (yaw): palm facing the camera = middle (press C to set neutral) |
| Gripper | opens / closes | open hand = open, fist = closed |

Tips
- Keep your hand 50-80 cm from the camera, in good light, palm facing the camera.
- Press N with your hand comfortably near, F with it far (2 s each). Press C with your palm facing the camera to set neutral yaw.
- No hand in view = the arm holds still. Q quits (the arm goes to its sleep pose).
- Poses that would put the gripper into the table are blocked ("blocked: end effector z" in the log).
- Keep the space around and above the arm clear.

Older single-purpose script: `px100_hand_follow.py` (x = waist, y = height, depth = reach; needs a tracker that sends depth).
