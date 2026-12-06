"""Gripper-only hand follow: gripper opening ~ hand openness (0 fist .. 1 open) from mac_hand_tracker.py.
Never commands the arm. Usage: python3 px100_gripper_follow.py [--test] [seconds]
  --test : run a gentle direction check (partial steps) first and print joint-state readbacks.
"""
import socket, sys, threading, time
from interbotix_common_modules.common_robot.robot import robot_shutdown, robot_startup
from interbotix_xs_modules.xs_robot.arm import InterbotixManipulatorXS

P_CLOSED, P_OPEN = -0.451, 0.782   # fallback range (rad); re-measured at startup by slow stall detection
BACKOFF = 0.012                    # command this far inside the stall point (no continuous stall)
SNAP_LO, SNAP_HI = 0.25, 0.80      # smoothed openness below/above -> fully closed/open
CUR_LIMIT = 250                    # Current_Limit (2.69 mA/unit ~ 0.67 A) while in position mode
EMA = 0.3
GRIP_STEP = 0.05
STALE = 0.5
MIN_N = 3
PROFILE_VEL = 150                  # Dynamixel velocity profile units (0.229 rpm each): ~34 rpm, gentle

bot = InterbotixManipulatorXS(robot_model='px100', robot_name='px100',
                              group_name='arm', gripper_name='gripper')
robot_startup()
core = bot.gripper.core
bot.gripper.gripper_moving = False   # disable the pwm-limit timer (would publish cmd 0 in position mode)

def gpos():
    return core.robot_get_single_joint_state('gripper')['position']

def grip_cmd(frac):                  # frac 0 closed .. 1 open
    lo, hi = P_CLOSED + BACKOFF, P_OPEN - BACKOFF
    if frac <= SNAP_LO: return lo
    if frac >= SNAP_HI: return hi
    return lo + (frac - SNAP_LO) / (SNAP_HI - SNAP_LO) * (hi - lo)

def send(frac):
    core.robot_write_joint_command('gripper', grip_cmd(frac))

orig_cur = None
try:
    orig_cur = core.robot_get_motor_registers('single', 'gripper', 'Current_Limit')[0]
    core.robot_set_motor_registers('single', 'gripper', 'Current_Limit', CUR_LIMIT)
    print(f'Current_Limit {orig_cur} -> {CUR_LIMIT}', flush=True)
except Exception as e:
    print('Current_Limit not set:', e, flush=True)
core.robot_set_operating_modes('single', 'gripper', 'position',
                               profile_type='velocity', profile_velocity=PROFILE_VEL,
                               profile_acceleration=50)
print(f'gripper start pos={gpos():.3f}', flush=True)

def seek(direction, step=0.04, dt=0.6):
    """Creep toward an end stop until the position stops following the target (2 checks in a row).
    Hard-clamped to the known range +/-0.12 rad so a false stall can never drive far."""
    lo_hard, hi_hard = P_CLOSED - 0.12, P_OPEN + 0.12
    p = gpos(); tgt = p; stalls = 0
    for _ in range(60):
        tgt = max(lo_hard, min(hi_hard, p + direction * step * 2))
        core.robot_write_joint_command('gripper', tgt); time.sleep(dt)
        q = gpos()
        if abs(q - p) < 0.006 and abs(tgt - q) > 0.03: stalls += 1
        elif abs(tgt - q) <= 0.03 and tgt in (lo_hard, hi_hard): stalls = 2   # reached clamp
        else: stalls = 0
        p = q
        if stalls >= 2:
            core.robot_write_joint_command('gripper', p - direction * BACKOFF); time.sleep(0.4)
            return p
    return gpos()

def direction_test():
    for frac in (0.5, 0.0, 1.0, 0.5):
        send(frac); time.sleep(3.0)
        print(f'test frac={frac:.2f} cmd={grip_cmd(frac):.3f} measured={gpos():.3f}', flush=True)

latest = {'t': 0.0, 'v': None, 'n': 0}   # v=None -> no hand; only the newest sample is kept
def reader():
    while True:
        try:
            sk = socket.create_connection(('host.docker.internal', 5600))
            for line in sk.makefile():
                v = line.split()
                if len(v) in (3, 4):
                    try: val = tuple(map(float, v))[:3]
                    except ValueError: continue
                    latest['n'] += 1; latest['v'] = val
                else:
                    latest['n'] = 0; latest['v'] = None
                latest['t'] = time.time()
        except OSError:
            pass
        latest['v'] = None; latest['n'] = 0; time.sleep(1.0)
threading.Thread(target=reader, daemon=True).start()

args = [a for a in sys.argv[1:] if not a.startswith('--')]
duration = float(args[0]) if args else 1e9
t_end = time.time() + duration
g_s = None; g_sent = None; present = False; t_log = 0.0
try:
    if '--nocal' not in sys.argv:
        P_OPEN = seek(+1); P_CLOSED = seek(-1)
        print(f'calibrated: closed={P_CLOSED:.3f} open={P_OPEN:.3f}', flush=True)
    if '--test' in sys.argv: direction_test()
    while time.time() < t_end:
        time.sleep(0.05)
        v, n, age = latest['v'], latest['n'], time.time() - latest['t']
        if v is None or n < MIN_N or age > STALE:
            if present: print('hand lost: holding', flush=True)
            present = False; g_s = None
            continue
        if not present: print('hand present', flush=True)
        present = True
        op = max(0.0, min(1.0, v[2]))
        g_s = op if g_s is None else EMA * op + (1 - EMA) * g_s
        if g_sent is None or abs(g_s - g_sent) > GRIP_STEP:
            send(g_s); g_sent = g_s
            print(f'open={op:.2f} smooth={g_s:.2f} cmd={grip_cmd(g_s):.3f} measured={gpos():.3f}', flush=True)
except KeyboardInterrupt:
    pass
finally:
    try:
        core.robot_set_operating_modes('single', 'gripper', 'pwm', profile_type='velocity')
        if orig_cur is not None: core.robot_set_motor_registers('single', 'gripper', 'Current_Limit', orig_cur)
        bot.gripper.release(1.0)
    except Exception as e:
        print('restore failed', e)
    robot_shutdown()
