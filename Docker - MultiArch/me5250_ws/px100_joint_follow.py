"""Direct 4-joint hand control for the PX100 (tracker: mac_hand_tracker.py, lines 'x y open depth yaw' or 'none').
  Joint 1 waist     <- hand left/right
  Joint 2 shoulder  <- hand down = lean forward, hand up = lean back
  Joint 3 elbow     <- hand near = stretch out, far = fold in (depth, N/F calibrated)
  Joint 4 wrist     <- hand yaw (turn the palm about a vertical axis; C key sets neutral)
  Gripper           <- hand open/closed fist (snap closed <=0.25, open >=0.80)
Hand lost -> no commands, arm holds. Every target is checked with forward kinematics (end effector must stay above TABLE_Z).
Env: HAND_PORT (5600), DRY_RUN=1 (print only).
"""
import socket, time, os, signal, threading
import numpy as np, modern_robotics as mr
from interbotix_common_modules.common_robot.robot import robot_shutdown, robot_startup
from interbotix_xs_modules.xs_robot.arm import InterbotixManipulatorXS
from interbotix_xs_modules.xs_robot import mr_descriptions as mrd

MOVE_T = 0.35           # s per command (commands overlap: each one retargets the move in progress)
ACCEL_T = 0.12          # s ramp up/down inside each move
MIN_PERIOD = 0.08       # s between arm commands
DB = 0.012              # rad deadband per joint
EMA = 0.5               # smoothing of joint targets
TABLE_Z = 0.035         # m, end-effector must stay above this (base frame)
WAIST_R = 1.2
SH = (-0.7, 0.5)        # shoulder: hand up .. hand down
EL = (1.2, -0.6)        # elbow: far (fold) .. near (stretch)
WR_GAIN, WR_LIM = 1.2, 1.0
Y_RANGE = (0.15, 0.85)  # usable hand-y band of the frame
GRIP_STEP, BACKOFF = 0.03, 0.10       # stay 0.10 rad off the end stops: the gripper never stalls against them (limits current surge)
P_CLOSED, P_OPEN = -0.534, 0.842     # measured gripper end stops (rad)
SNAP_LO, SNAP_HI = 0.25, 0.80
STALE, MIN_N = 0.5, 3
DRY = os.environ.get('DRY_RUN') == '1'
PORT = int(os.environ.get('HAND_PORT', '5600'))
LIM = [(-1.0, 0.6), (-1.2, 1.3), (-1.0, 1.0)]       # shoulder, elbow, wrist soft limits

clamp = lambda v, a, b: max(a, min(b, v))
d = mrd.px100
def ee_z(j4):
    return float(mr.FKinSpace(d.M, d.Slist, np.array(j4))[2, 3])

bot = InterbotixManipulatorXS(robot_model='px100', robot_name='px100', group_name='arm',
                              gripper_name='gripper', moving_time=MOVE_T)
robot_startup()
signal.signal(signal.SIGINT, signal.default_int_handler); signal.signal(signal.SIGTERM, signal.default_int_handler)
core = bot.gripper.core
if not DRY:
    # Make sure the arm motors really have torque (they can come up limp): hold the present pose first, then enable.
    _names = ['waist', 'shoulder', 'elbow', 'wrist_angle']
    _cur = [core.joint_states.position[core.js_index_map[n]] for n in _names]
    bot.arm.set_joint_positions(_cur, moving_time=1.0, blocking=False); time.sleep(1.2)
    core.robot_torque_enable('group', 'arm', True); time.sleep(0.5)
    print('arm torque enabled, present pose', [round(c, 2) for c in _cur], flush=True)
    bot.arm.go_to_home_pose()
    core.robot_set_operating_modes('single', 'gripper', 'position',
                                   profile_type='velocity', profile_velocity=150, profile_acceleration=0)
    bot.gripper.gripper_moving = False
    _gp = core.joint_states.position[core.js_index_map['gripper']]
    core.robot_write_joint_command('gripper', _gp); time.sleep(0.3)      # hold present position, then torque on
    core.robot_torque_enable('single', 'gripper', True); time.sleep(0.3)
def grip_cmd(f):
    lo, hi = P_CLOSED + BACKOFF, P_OPEN - BACKOFF
    return lo if f <= SNAP_LO else hi if f >= SNAP_HI else lo + (f - SNAP_LO) / (SNAP_HI - SNAP_LO) * (hi - lo)

# Torque + supply watcher: if any arm motor loses torque (power dip / reboot / hardware error) stop ALL commands and log it.
halted = {'on': False}; vmin = {'v': 99.0}
def watcher():
    log = open('/root/me5250_ws/torque_watch.log', 'a', buffering=1)
    log.write(f"{time.strftime('%H:%M:%S')} watcher started\n")
    while True:
        time.sleep(1.5)
        try:
            tq = list(core.robot_get_motor_registers('group', 'arm', 'Torque_Enable'))
            vv = [x / 10.0 for x in core.robot_get_motor_registers('group', 'arm', 'Present_Input_Voltage')]
            hw = list(core.robot_get_motor_registers('group', 'arm', 'Hardware_Error_Status'))
        except Exception as e:
            log.write(f"{time.strftime('%H:%M:%S')} watcher read failed: {e}\n"); continue
        if vv: vmin['v'] = min(vmin['v'], min(vv))
        if vv and min(vv) < 10.5: log.write(f"{time.strftime('%H:%M:%S')} LOW VOLTAGE {vv}\n")
        if any(hw): log.write(f"{time.strftime('%H:%M:%S')} HARDWARE ERROR {hw} (waist,shoulder,elbow,wrist)\n")
        if tq and not all(tq) and not halted['on']:
            halted['on'] = True
            msg = f"{time.strftime('%H:%M:%S')} TORQUE LOST torque={tq} volt={vv} hw_err={hw} - commands halted"
            log.write(msg + "\n"); print(msg, flush=True)

latest = {'t': 0.0, 'v': None, 'n': 0}
def reader():
    sk = socket.create_connection(('host.docker.internal', PORT))
    for line in sk.makefile():
        v = line.split()
        if len(v) == 5:
            try: latest['v'] = tuple(map(float, v)); latest['n'] += 1
            except ValueError: continue
        else:
            latest['v'] = None; latest['n'] = 0
        latest['t'] = time.time()
    latest['v'] = None; latest['n'] = 0
threading.Thread(target=reader, daemon=True).start()
if not DRY: threading.Thread(target=watcher, daemon=True).start()

tgt_s = None; sent = None; t_sent = 0.0; g_s = None; g_sent = None; present = False; last_log = 0.0
try:
    while True:
        time.sleep(0.03)
        if halted['on']:
            continue
        v, n, age = latest['v'], latest['n'], time.time() - latest['t']
        if v is None or n < MIN_N or age > STALE:
            if present: print('hand lost: holding', flush=True)
            present = False; tgt_s = None; g_s = None
            continue
        if not present: print('hand present', flush=True)
        present = True
        x, y, op, depth, yaw = v
        yn = clamp((y - Y_RANGE[0]) / (Y_RANGE[1] - Y_RANGE[0]), 0.0, 1.0)
        raw = [clamp((0.5 - x) * 2.4, -WAIST_R, WAIST_R),
               SH[0] + yn * (SH[1] - SH[0]),
               EL[0] + clamp(depth, 0.0, 1.0) * (EL[1] - EL[0]),
               clamp(yaw * WR_GAIN, -WR_LIM, WR_LIM)]
        tgt_s = raw if tgt_s is None else [EMA * r + (1 - EMA) * s for r, s in zip(raw, tgt_s)]
        j = [tgt_s[0]] + [clamp(tgt_s[i + 1], *LIM[i]) for i in range(3)]
        for _ in range(40):                 # table guard: lean the shoulder back, then unfold the elbow, until clear of the table
            if ee_z(j) >= TABLE_Z: break
            if j[1] > LIM[0][0] + 1e-6: j[1] = max(LIM[0][0], j[1] - 0.05)
            elif j[2] > LIM[1][0] + 1e-6: j[2] = max(LIM[1][0], j[2] - 0.05)
            else: break
        if sent is None or max(abs(a - b) for a, b in zip(j, sent)) > DB:
            if time.time() - t_sent >= MIN_PERIOD:
                z = ee_z(j)
                if z < TABLE_Z:
                    if time.time() - last_log > 1: print(f'blocked: end effector z={z:.3f} < {TABLE_Z}', flush=True); last_log = time.time()
                elif DRY:
                    print(f'DRY joints={[round(q, 2) for q in j]} ee_z={z:.3f}', flush=True); sent = j; t_sent = time.time()
                else:
                    if bot.arm.set_joint_positions(j, moving_time=MOVE_T, accel_time=ACCEL_T, blocking=False):
                        sent = j; t_sent = time.time()
        op = clamp(op, 0.0, 1.0)
        g_s = op if g_s is None else EMA * op + (1 - EMA) * g_s
        gc = grip_cmd(g_s)
        if not DRY and (g_sent is None or abs(gc - g_sent) > GRIP_STEP):
            core.robot_write_joint_command('gripper', gc); g_sent = gc
except KeyboardInterrupt:
    pass
finally:
    if DRY:
        robot_shutdown(); raise SystemExit
    try: core.robot_set_operating_modes('single', 'gripper', 'pwm', profile_type='velocity')
    except Exception: pass
    bot.arm.go_to_sleep_pose(); robot_shutdown()
