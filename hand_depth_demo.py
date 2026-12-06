"""Standalone hand-depth demo (camera + MediaPipe). Keys: n = calibrate NEAR (2 s), f = calibrate FAR (2 s),
r = reset defaults, q = quit. Does not talk to the robot or the tracker socket."""
import time, cv2, mediapipe as mp
from hand_depth import HandDepth, depth01_to_reach_x

est = HandDepth()
hands = mp.solutions.hands.Hands(max_num_hands=1, min_detection_confidence=0.6, min_tracking_confidence=0.5)
cap = cv2.VideoCapture(0)
if not cap.isOpened():
    raise SystemExit('Cannot open camera (busy or no permission)')
cal_until, cal_name, msg = 0, '', 'n/f = calibrate near/far, q = quit'
while True:
    ok, frame = cap.read()
    if not ok: break
    frame = cv2.flip(frame, 1); h, w = frame.shape[:2]
    res = hands.process(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))
    d = None
    if res.multi_hand_landmarks:
        lm = res.multi_hand_landmarks[0]
        mp.solutions.drawing_utils.draw_landmarks(frame, lm, mp.solutions.hands.HAND_CONNECTIONS)
        d = est.update(lm.landmark, w, h)
    else:
        est.update(None, w, h)
    if cal_until and time.time() > cal_until:
        v = est.calibrate_end(); cal_until = 0
        msg = f'{cal_name} set: size={v:.3f}' if v else f'{cal_name}: no hand seen, not set'
    if d is not None:
        cv2.rectangle(frame, (20, 60), (50, 360), (255, 255, 255), 2)
        y = int(360 - d * 300); cv2.rectangle(frame, (20, y), (50, 360), (0, 200, 0), -1)
        cv2.putText(frame, f'depth={d:.2f} reach_x={depth01_to_reach_x(d):.3f} m size={est.last_size:.3f}',
                    (60, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
    cv2.putText(frame, f'{"CALIBRATING " + cal_name if cal_until else msg}', (60, h - 15), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 2)
    cv2.imshow('hand depth demo (q to quit)', frame)
    k = cv2.waitKey(1) & 0xFF
    if k == ord('q'): break
    if k in (ord('n'), ord('f')) and not cal_until:
        cal_name = 'near' if k == ord('n') else 'far'
        est.calibrate_begin(cal_name); cal_until = time.time() + 2.0
    if k == ord('r'): est = HandDepth()
cap.release(); cv2.destroyAllWindows()
