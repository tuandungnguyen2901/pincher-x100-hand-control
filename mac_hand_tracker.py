"""Mac-side hand tracker: webcam + MediaPipe, preview window, and a localhost TCP
server that streams 'x y open' lines (x,y in 0..1, mirrored; open 0=fist..1=open hand).
Run:  .venv-bridge/bin/python mac_hand_tracker.py     (press q in the window to quit)
"""
import math, socket, sys, threading, time, cv2, mediapipe as mp
import os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from hand_depth import HandDepth
depth_est = HandDepth()

clients, lock = [], threading.Lock()
srv = socket.socket(); srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
srv.bind(('127.0.0.1', 5600)); srv.listen(2)
def accept():
    while True:
        c, _ = srv.accept()
        with lock: clients.append(c)
        print('node connected', flush=True)
threading.Thread(target=accept, daemon=True).start()

hands = mp.solutions.hands.Hands(max_num_hands=1, model_complexity=0,
                                 min_detection_confidence=0.6, min_tracking_confidence=0.5)
pose = mp.solutions.pose.Pose(model_complexity=0, min_detection_confidence=0.5, min_tracking_confidence=0.5)
tilt_s = 0.0; POSE_BLEND = 0.0       # pose cue is shown but not mixed into depth (joint control uses hand size directly)
avail = 0.0; pose_score = None; head_lean = 0.0      # pose-based 'reaching forward' cue (arm + head)
cal_until, cal_name, show_help, cal_msg, cal_show = 0, '', True, '', 0
MIN_FRAMES = 4      # consecutive detections required before 'hand present'
streak = 0
cap = cv2.VideoCapture(0)
if not cap.isOpened():
    raise SystemExit('Cannot open camera (grant Terminal camera access in System Settings > Privacy)')
HELP = ['JOINT 1 WAIST    : HAND LEFT / RIGHT',
        'JOINT 2 SHOULDER : HAND DOWN = LEAN FORWARD',
        '                   HAND UP   = LEAN BACK',
        'JOINT 3 ELBOW    : HAND NEAR = STRETCH OUT',
        '                   HAND FAR  = FOLD IN',
        'JOINT 4 WRIST    : TILT HAND LEFT / RIGHT',
        'GRIPPER          : OPEN HAND / CLOSED FIST',
        'NO HAND = ARM HOLDS STILL',
        'KEEP HAND 50-80 CM, GOOD LIGHT',
        'N / F = CALIBRATE NEAR / FAR', 'H = HIDE/SHOW HELP', 'Q = QUIT']
F = cv2.FONT_HERSHEY_SIMPLEX
while True:
    ok, frame = cap.read()
    if not ok:
        print('camera read failed - reconnecting', flush=True)
        with lock:
            for c in clients[:]:
                try: c.sendall(b'none\n')
                except OSError: clients.remove(c)
        cap.release(); time.sleep(1.0); cap = cv2.VideoCapture(0); continue
    frame = cv2.flip(frame, 1); h, w = frame.shape[:2]
    res = hands.process(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))
    msg = 'none\n'
    streak = streak + 1 if res.multi_hand_landmarks else 0
    depth = None
    if res.multi_hand_landmarks:
        lm = res.multi_hand_landmarks[0]
        mp.solutions.drawing_utils.draw_landmarks(frame, lm, mp.solutions.hands.HAND_CONNECTIONS)
        p = lm.landmark
        palm = [p[i] for i in (0, 5, 9, 13, 17)]
        x = sum(q.x for q in palm) / 5; y = sum(q.y for q in palm) / 5
        size = ((p[0].x - p[9].x) ** 2 + (p[0].y - p[9].y) ** 2) ** 0.5 or 1e-6
        tips = sum(((p[t].x - p[0].x) ** 2 + (p[t].y - p[0].y) ** 2) ** 0.5 for t in (8, 12, 16, 20)) / 4
        op = max(0.0, min(1.0, (tips / size - 1.0) / 0.9))
        depth = depth_est.update(p, w, h)
        tilt = math.atan2(p[9].x - p[0].x, -(p[9].y - p[0].y))
        tilt_s = 0.7 * tilt_s + 0.3 * max(-1.2, min(1.2, tilt))
        # --- body pose: arm extension toward the camera + head lean, fused into depth ---
        pr = pose.process(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)).pose_landmarks
        pose_score = None
        if pr:
            L = pr.landmark
            hx, hy = p[0].x, p[0].y                       # hand wrist (image coords)
            best = None
            for S, E, W in ((11, 13, 15), (12, 14, 16)):
                if min(L[S].visibility, L[E].visibility, L[W].visibility) < 0.4: continue
                d = (L[W].x - hx) ** 2 + (L[W].y - hy) ** 2
                if best is None or d < best[0]: best = (d, S, E, W)
            if best and best[0] < 0.05:                   # pose wrist must be near the tracked hand
                _, S, E, W = best
                pt = lambda i: (L[i].x * w, L[i].y * h, L[i].z * w)
                dist = lambda a, b: sum((u - v) ** 2 for u, v in zip(pt(a), pt(b))) ** 0.5
                arm_len = dist(S, E) + dist(E, W) or 1e-6
                fwd = (L[S].z - L[W].z) * w / arm_len     # >0: wrist closer to camera than shoulder
                arm_s = max(0.0, min(1.0, (fwd - 0.1) / 0.7))
                sw = dist(11, 12) or 1e-6
                nose_z = L[0].z; mid_z = (L[11].z + L[12].z) / 2
                head_lean = 0.8 * head_lean + 0.2 * max(0.0, min(1.0, (mid_z - nose_z) * w / sw / 0.5))
                pose_score = 0.85 * arm_s + 0.15 * head_lean
                for a, b in ((S, E), (E, W)):
                    cv2.line(frame, (int(L[a].x * w), int(L[a].y * h)), (int(L[b].x * w), int(L[b].y * h)), (255, 255, 0), 3)
                cv2.circle(frame, (int(L[0].x * w), int(L[0].y * h)), 8, (255, 255, 0), 2)
        avail = 0.9 * avail + 0.1 * (1.0 if pose_score is not None else 0.0)
        if depth is not None and pose_score is not None:
            depth = depth + POSE_BLEND * avail * (pose_score - depth)       # blend pose cue into hand depth
        elif depth is not None and avail > 0.02:
            pass
        if streak >= MIN_FRAMES and depth is not None:
            msg = f'{x:.4f} {y:.4f} {op:.3f} {depth:.3f} {tilt_s:.3f}\n'
        cv2.putText(frame, f'x={x:.2f} y={y:.2f} open={op:.2f}', (10, 30), F, 0.8, (0, 255, 0), 2)
        cv2.putText(frame, f'tilt={tilt_s:+.2f}', (10, 365), F, 0.5, (0, 255, 0), 1)
    else:
        depth_est.reset(); avail = 0.0; pose_score = None
    tracked = msg != 'none\n'
    if cal_until and time.time() > cal_until:
        v = depth_est.calibrate_end(); cal_until = 0
        cal_msg = f'{cal_name} set' if v else f'{cal_name}: no hand seen'
        cal_show = time.time() + 3
    with lock:
        for c in clients[:]:
            try: c.sendall(msg.encode())
            except OSError: clients.remove(c)
    # overlay: status label, depth bar, help panel
    lab, col = ('HAND TRACKED', (0, 200, 0)) if tracked else ('NO HAND - ARM HOLDING', (0, 0, 255))
    cv2.putText(frame, lab, (10, 60), F, 0.7, col, 2)
    cv2.rectangle(frame, (10, 80), (34, 260), (255, 255, 255), 2)
    cv2.putText(frame, 'FAR', (6, 278), F, 0.4, (255, 255, 255), 1)
    cv2.putText(frame, 'NEAR', (4, 75), F, 0.4, (255, 255, 255), 1)
    for fr in (0.0, 0.25, 0.5, 0.75, 1.0):      # ticks on the depth bar (elbow: 0 = folded in, 1 = stretched out)
        ty = int(260 - fr * 180); cv2.line(frame, (34, ty), (42, ty), (255, 255, 255), 1)
    cv2.putText(frame, 'ELBOW: FOLD', (46, 258), F, 0.4, (200, 200, 200), 1)
    cv2.putText(frame, 'STRETCH', (46, 88), F, 0.4, (200, 200, 200), 1)
    if depth is not None:
        cv2.putText(frame, f'depth={depth:.2f}', (10, 300), F, 0.5, (0, 255, 0), 1)
    if pose_score is not None:
        cv2.putText(frame, f'arm/head reach cue={pose_score:.2f}', (10, 320), F, 0.5, (255, 255, 0), 1)
        if pose_score > 0.5: cv2.putText(frame, 'REACHING FORWARD', (10, 345), F, 0.6, (0, 165, 255), 2)
    elif depth is not None:
        cv2.putText(frame, 'body not in view: using hand size only', (10, 320), F, 0.45, (150, 150, 150), 1)
    if depth is not None:
        yy = int(260 - max(0.0, min(1.0, depth)) * 180); cv2.rectangle(frame, (10, yy), (34, 260), (0, 200, 0), -1)
    if cal_until: cv2.putText(frame, f'CALIBRATING {cal_name.upper()} - hold hand there', (50, 100), F, 0.55, (0, 255, 255), 2)
    elif cal_name and time.time() < cal_show: cv2.putText(frame, cal_msg, (50, 100), F, 0.55, (0, 255, 255), 2)
    if show_help:
        pw, ph = 370, 20 * len(HELP) + 14
        x0, y0 = w - pw - 10, h - ph - 10
        ov = frame.copy(); cv2.rectangle(ov, (x0, y0), (x0 + pw, y0 + ph), (0, 0, 0), -1)
        frame = cv2.addWeighted(ov, 0.55, frame, 0.45, 0)
        for i, t in enumerate(HELP):
            cv2.putText(frame, t, (x0 + 8, y0 + 22 + 20 * i), F, 0.5, (255, 255, 255), 1)
    cv2.imshow('PX100 hand tracking (q to quit)', frame)
    k = cv2.waitKey(1) & 0xFF
    if k == ord('q'): print('quit key pressed', flush=True); break
    if k == ord('h'): show_help = not show_help
    if k in (ord('n'), ord('f')) and not cal_until:
        cal_name = 'near' if k == ord('n') else 'far'
        depth_est.calibrate_begin(cal_name); cal_until = time.time() + 2.0
