"""Follow the Mac hand tracker (mac_hand_tracker.py) with the PX100.
hand x -> waist, hand y -> reach/height, hand openness (0 fist .. 1 open) -> gripper, continuously.
Start the arm driver first (real arm, or sim: use_sim:=true), then:  python3 px100_hand_follow.py
NOTE: the driver's joint-state timer must leave time for services (see px100_20hz motor config).
"""
import socket, time, os, math
from interbotix_common_modules.common_robot.robot import robot_shutdown, robot_startup
from interbotix_xs_modules.xs_robot.arm import InterbotixManipulatorXS

MOVE_T = 1.0          # slow moves (s); raise speed only after the first test
EMA = 0.3             # smoothing of hand openness
GRIP_STEP = 0.03      # only update gripper when the target moves > 0.03 rad

bot = InterbotixManipulatorXS(robot_model='px100', robot_name='px100',
                              group_name='arm', gripper_name='gripper',
                              moving_time=MOVE_T)
robot_startup()
import signal      # rclpy's own SIGINT handler kills the context before the sleep pose; use plain KeyboardInterrupt
signal.signal(signal.SIGINT, signal.default_int_handler)
signal.signal(signal.SIGTERM, signal.default_int_handler)
core = bot.gripper.core
DRY = os.environ.get('DRY_RUN') == '1'      # DRY_RUN=1: only print targets, never move the arm
PORT = int(os.environ.get('HAND_PORT', '5600'))
if not DRY:
    bot.arm.go_to_home_pose()

# Gripper: position mode between the MEASURED end stops (closed=-0.534, open=0.842 rad; measured on this arm).
P_CLOSED, P_OPEN = -0.534, 0.842
BACKOFF = 0.012                  # stay this far from the stall so the motor does not push against the end stop
SNAP_LO, SNAP_HI = 0.25, 0.80    # openness <=0.25 -> fully closed, >=0.80 -> fully open
if not DRY:
    core.robot_set_operating_modes('single', 'gripper', 'position',
                                   profile_type='velocity', profile_velocity=150, profile_acceleration=0)
    bot.gripper.gripper_moving = False   # else the Interbotix timer may publish a 0 rad goal
print(f'gripper range: closed={P_CLOSED:.3f} open={P_OPEN:.3f}', flush=True)
def grip_cmd(frac):                       # frac 0 closed .. 1 open
    lo, hi = P_CLOSED + BACKOFF, P_OPEN - BACKOFF
    if frac <= SNAP_LO: return lo
    if frac >= SNAP_HI: return hi
    return lo + (frac - SNAP_LO) / (SNAP_HI - SNAP_LO) * (hi - lo)

# Reader thread: drain the socket continuously, keep ONLY the newest sample (no backlog).
import threading
latest = {'t': 0.0, 'v': None, 'n': 0}      # v=None -> no hand
def reader():
    sk = socket.create_connection(('host.docker.internal', PORT))
    for line in sk.makefile():
        v = line.split()
        if len(v) in (3, 4):
            try:
                val = tuple(map(float, v))
                if len(val) == 3: val = val + (0.5,)     # old tracker: mid reach
            except ValueError: continue
            latest['n'] += 1
            latest['v'] = val
        else:
            latest['n'] = 0; latest['v'] = None
        latest['t'] = time.time()
    latest['v'] = None; latest['n'] = 0
threading.Thread(target=reader, daemon=True).start()

STALE = 0.5        # no fresh hand sample for this long -> hold still
MIN_N = 3          # consecutive hand samples needed before moving
DB_WAIST = 0.04    # rad deadband
DB_Z = 0.012       # m deadband
DB_REACH = 0.01    # m deadband for reach
REACH_MIN, REACH_MAX = 0.10, 0.24   # wider forward/back range
PITCHES = (0.0, 0.3, -0.3, 0.6, 0.9, 1.2, -0.6, -0.9)   # gripper pitch candidates (rad), measured reachable grid
DEPTH_GAIN = 1.6                    # amplify depth around the middle so small hand moves reach further
MIN_PERIOD = 0.4   # s between arm commands
# Hand very high -> arm straight up. Joint angles (rad) for a vertical PX100 (waist follows x):
#   shoulder = -atan(0.035/0.100) = -0.3367  (upper arm link is tilted 19.3 deg forward of its joint axis line)
#   elbow    = -pi/2 - shoulder   = -1.2341  (forearm vertical, pointing up)
#   wrist    = 0                  (gripper continues the forearm line, pointing up)
# Zero pose (all 0) is the arm stretched horizontally forward: EE at (0.249, 0, 0.193).
# FK of the vertical pose: EE at (0, 0, 0.413), approach axis = +z.
SH_V = -math.atan2(0.035, 0.100)
VERT = [SH_V, -math.pi / 2 - SH_V, 0.0]
Y_START, Y_FULL = 0.32, 0.16        # y<Y_START starts blending, y<Y_FULL fully vertical
Y_OFF, Y_FULL_OFF = 0.36, 0.22      # hysteresis: release blending when y>Y_OFF, full when y>Y_FULL_OFF
DB_B = 0.08                         # deadband on blend factor
MOVE_T_V = 1.5                      # slower moves when the vertical pose is involved
active = False; full = False; b_sent = 0.0; last_theta = None
g_s = None; g_sent = None; w_sent = None; z_sent = None; r_sent = None; t_sent = 0.0; present = False
try:
    while True:
        time.sleep(0.05)
        v, n, age = latest['v'], latest['n'], time.time() - latest['t']
        if v is None or n < MIN_N or age > STALE:
            if present: print('hand lost: holding', flush=True)
            present = False; g_s = None       # restart smoothing on re-entry
            continue
        if not present: print('hand present', flush=True)
        present = True
        x, y, op, depth = v
        waist = max(-1.2, min(1.2, (0.5 - x) * 2.4))
        z = 0.08 + (1.0 - max(0.0, min(1.0, y))) * 0.17      # 0.08..0.25 m
        dq = max(0.0, min(1.0, (depth - 0.5) * DEPTH_GAIN + 0.5))
        reach = REACH_MIN + dq * (REACH_MAX - REACH_MIN)
        # blend factor b: 0 = normal follow, 1 = straight up (with hysteresis)
        if not active and y < Y_START: active = True
        elif active and y > Y_OFF: active = False; full = False
        if active:
            if y < Y_FULL: full = True
            elif y > Y_FULL_OFF: full = False
            b = 1.0 if full else max(0.0, min(1.0, (Y_START - y) / (Y_START - Y_FULL)))
        else:
            b = 0.0
        vert_only = b >= 1.0 and b_sent >= 1.0     # fully vertical: z/reach no longer matter
        changed = (w_sent is None or abs(waist - w_sent) > DB_WAIST or abs(b - b_sent) > DB_B
                   or (b_sent >= 1.0 and b < 1.0) or (b_sent < 1.0 and b >= 1.0)
                   or (not vert_only and (abs(z - z_sent) > DB_Z or abs(reach - r_sent) > DB_REACH)))
        if time.time() - t_sent >= MIN_PERIOD and changed:
            t_sent = time.time()
            theta = last_theta
            if b < 1.0:
                ok = False
                for pitch in PITCHES:      # gripper pitch is free: try several so near/far/low poses stay reachable
                    th, ok = bot.arm.set_ee_pose_components(x=reach, z=z, pitch=pitch, execute=False)
                    if ok: theta = list(th)[1:4]; break
            else:
                ok = True
            if theta is None and b > 0.0: theta = list(VERT)
            if (b < 1.0 and not ok and b == 0.0) or theta is None and b < 1.0:
                print(f'unreachable x={reach:.3f} z={z:.3f}, skipped', flush=True)
            else:
                last_theta = theta
                tgt = [(1 - b) * theta[k] + b * VERT[k] for k in range(3)] if b > 0.0 else theta
                joints = [waist] + tgt
                mt = MOVE_T_V if (b > 0.0 or b_sent > 0.0) else MOVE_T
                if DRY:
                    print(f'DRY y={y:.2f} b={b:.2f} target={[round(q, 3) for q in joints]}', flush=True)
                    sent = True
                else:
                    sent = bot.arm.set_joint_positions(joints, moving_time=mt, blocking=False)
                    if not sent: print(f'joint limits, skipped {joints}', flush=True)
                if sent:
                    w_sent, z_sent, r_sent, b_sent = waist, z, reach, b
        op = max(0.0, min(1.0, op))
        g_s = op if g_s is None else EMA * op + (1 - EMA) * g_s
        gc = grip_cmd(g_s)
        if not DRY and (g_sent is None or abs(gc - g_sent) > GRIP_STEP):
            core.robot_write_joint_command('gripper', gc)
            g_sent = gc
except KeyboardInterrupt:
    pass
finally:
    if DRY:
        robot_shutdown(); raise SystemExit
    try:
        core.robot_set_operating_modes('single', 'gripper', 'pwm', profile_type='velocity')
    except Exception:
        pass
    bot.arm.go_to_sleep_pose(); robot_shutdown()
