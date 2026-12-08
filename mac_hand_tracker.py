"""Mac-side hand tracker: webcam + MediaPipe, preview window with an on-screen tutorial, and a localhost TCP
server that streams one line per frame: 'x y open depth yaw' (or 'none' when no hand).
  x,y 0..1 (mirrored image), open 0=fist..1=open hand, yaw = palm turn about the vertical axis (rad, 0 = palm facing camera),
  depth = 0 far .. 1 near (hand size, N/F calibrated).
Run:  .venv-bridge/bin/python mac_hand_tracker.py     (q quits, n/f = calibrate near/far, c = neutral yaw, h = hide help)
"""
import math, os, socket, sys, threading, time, cv2, mediapipe as mp
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from hand_depth import HandDepth
depth_est = HandDepth()
cal_until, cal_name, cal_msg, cal_show = 0, '', '', 0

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
MIN_FRAMES = 4      # consecutive detections required before 'hand present'
streak = 0; yaw_s = 0.0; yaw0 = 0.0; show_help = True
cap = cv2.VideoCapture(0)
if not cap.isOpened():
    raise SystemExit('Cannot open camera (grant Terminal camera access in System Settings > Privacy)')
HELP = ['JOINT 1 WAIST    : HAND LEFT / RIGHT',
        'JOINT 2 SHOULDER : HAND DOWN = LEAN FORWARD',
        '                   HAND UP   = LEAN BACK',
        'JOINT 3 ELBOW    : HAND NEAR = STRETCH OUT',
        '                   HAND FAR  = FOLD IN',
        'JOINT 4 WRIST    : TURN HAND (YAW), PALM TO',
        '                   CAMERA = MIDDLE',
        'GRIPPER          : OPEN HAND / CLOSED FIST',
        'NO HAND = ARM HOLDS STILL',
        'KEEP HAND 40-80 CM, GOOD LIGHT',
        'N / F = CALIBRATE NEAR / FAR', 'C = SET NEUTRAL YAW', 'H = HIDE/SHOW HELP', 'Q = QUIT']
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
    have = False; depth = None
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
        # yaw: how far the pinky-side of the palm is behind (+) / in front of (-) the index side
        yaw = math.atan2(p[17].z - p[5].z, abs(p[17].x - p[5].x) + 1e-6)
        yaw_raw = max(-1.0, min(1.0, yaw))
        yaw_s = 0.7 * yaw_s + 0.3 * yaw_raw
        have = True
        if streak >= MIN_FRAMES and depth is not None:
            msg = f'{x:.4f} {y:.4f} {op:.3f} {depth:.3f} {yaw_s - yaw0:.3f}\n'
        cv2.putText(frame, f'x={x:.2f} y={y:.2f} open={op:.2f}', (10, 30), F, 0.8, (0, 255, 0), 2)
        cv2.putText(frame, f'yaw={yaw_s - yaw0:+.2f}  depth={0.0 if depth is None else depth:.2f}', (10, 95), F, 0.6, (0, 255, 0), 2)
    else:
        depth_est.reset()
    tracked = msg != 'none\n'
    if cal_until and time.time() > cal_until:
        v = depth_est.calibrate_end(); cal_until = 0
        cal_msg = f'{cal_name} set' if v else f'{cal_name}: no hand seen'; cal_show = time.time() + 3
    with lock:
        for c in clients[:]:
            try: c.sendall(msg.encode())
            except OSError: clients.remove(c)
    lab, col = ('HAND TRACKED', (0, 200, 0)) if tracked else ('NO HAND - ARM HOLDING', (0, 0, 255))
    cv2.putText(frame, lab, (10, 60), F, 0.7, col, 2)
    # yaw gauge: horizontal bar, centre = neutral, left = fold (negative), right = stretch (positive)
    gx0, gx1, gy = 10, 250, 125
    cv2.rectangle(frame, (gx0, gy), (gx1, gy + 16), (255, 255, 255), 2)
    cv2.line(frame, ((gx0 + gx1) // 2, gy - 4), ((gx0 + gx1) // 2, gy + 20), (255, 255, 255), 1)
    cv2.putText(frame, 'WRIST YAW', (gx0, gy - 8), F, 0.45, (200, 200, 200), 1)
    if have:
        v = max(-1.0, min(1.0, (yaw_s - yaw0)))
        cx = int((gx0 + gx1) / 2 + v * (gx1 - gx0) / 2)
        cv2.rectangle(frame, (cx - 5, gy + 1), (cx + 5, gy + 15), (0, 200, 0), -1)
    cv2.rectangle(frame, (10, 160), (34, 340), (255, 255, 255), 2)       # depth bar: near (top) .. far (bottom)
    cv2.putText(frame, 'NEAR=STRETCH', (40, 175), F, 0.4, (200, 200, 200), 1); cv2.putText(frame, 'FAR=FOLD', (40, 338), F, 0.4, (200, 200, 200), 1)
    if depth is not None:
        yy = int(340 - max(0.0, min(1.0, depth)) * 180); cv2.rectangle(frame, (10, yy), (34, 340), (0, 200, 0), -1)
    if cal_until: cv2.putText(frame, f'CALIBRATING {cal_name.upper()} - hold hand there', (50, 100), F, 0.55, (0, 255, 255), 2)
    elif cal_name and time.time() < cal_show: cv2.putText(frame, cal_msg, (50, 100), F, 0.55, (0, 255, 255), 2)
    if show_help:
        pw, ph = 380, 20 * len(HELP) + 14
        x0, y0 = w - pw - 10, h - ph - 10
        ov = frame.copy(); cv2.rectangle(ov, (x0, y0), (x0 + pw, y0 + ph), (0, 0, 0), -1)
        frame = cv2.addWeighted(ov, 0.55, frame, 0.45, 0)
        for i, t in enumerate(HELP):
            cv2.putText(frame, t, (x0 + 8, y0 + 22 + 20 * i), F, 0.48, (255, 255, 255), 1)
    cv2.imshow('PX100 hand tracking (q to quit)', frame)
    k = cv2.waitKey(1) & 0xFF
    if k == ord('q'): print('quit key pressed', flush=True); break
    if k == ord('h'): show_help = not show_help
    if k in (ord('n'), ord('f')) and not cal_until:
        cal_name = 'near' if k == ord('n') else 'far'
        depth_est.calibrate_begin(cal_name); cal_until = time.time() + 2.0
    if k == ord('c'): yaw0 = yaw_s; print(f'neutral yaw set to {yaw0:+.2f}', flush=True)
