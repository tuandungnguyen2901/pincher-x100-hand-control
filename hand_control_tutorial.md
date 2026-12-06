# PX100 hand control: one hand motion per joint

Run: tracker on the Mac (`.venv-bridge/bin/python mac_hand_tracker.py`), arm driver in the container, then `python3 px100_joint_follow.py` in `/root/me5250_ws`.

| Joint | What it does | Your hand |
|---|---|---|
| 1 Waist | turns the arm sideways | move hand left / right |
| 2 Shoulder | leans the arm forward / back (reaching) | hand down = lean forward, hand up = lean back |
| 3 Elbow | stretches out / folds in | hand near the camera = stretch, far = fold (calibrate with N and F) |
| 4 Wrist | tilts the gripper | tilt your hand left / right |
| Gripper | opens / closes | open hand = open, fist = closed |

Tips
- Keep your hand 50-80 cm from the camera, in good light, palm facing the camera.
- Press N with your hand comfortably near, F with it far (2 s each) so Joint 3 uses your own range.
- No hand in view = the arm holds still. Q quits (the arm goes to its sleep pose).
- Poses that would put the gripper into the table are blocked ("blocked: end effector z" in the log).
- Keep the space around and above the arm clear.

Older single-purpose script: `px100_hand_follow.py` (x = waist, y = height, depth = reach).
