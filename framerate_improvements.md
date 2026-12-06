# PX100 hand-follow: latency / frame-rate improvements

Investigation only. Nothing was edited, restarted or commanded. Measurements made 2026-12-04.

## 1. Where the time goes (measured)

| Stage | Measured | Notes |
|---|---|---|
| Webcam capture (AVFoundation) | 29-30 fps, 33 ms/frame, default is 1280x720 | CAP_PROP_FPS reports 29.0. 640x480, MJPG and CAP_PROP_BUFFERSIZE=1 made no difference (camera is the 30 fps cap; BUFFERSIZE is ignored by AVFoundation). 320x240 request is ignored (stays 640x480). |
| MediaPipe Hands, complexity 0 | 12.2 ms avg (720p), 14.1 ms (480p), max ~19 ms | Resolution does not matter (MP resizes internally). Fits inside the 33 ms camera period, so no frame queue builds up. |
| TCP hop container to host (echo test) | connect 6.9 ms, RTT median 0.17 ms, p95 0.29 ms | The network hop is NOT the 15 ms. It is essentially free. |
| `/px100/joint_states` | 19.99 Hz, min/max period 32/80 ms | Matches update_rate 20. |
| Serial read | ~15 ms each | Matches the FTDI 16 ms latency timer (see section 2). Writes are not delayed by it; only reads wait for the timer. |
| Follower loop (px100_hand_follow.py) | polls every 50 ms; sends an arm command at most every **MIN_PERIOD = 0.4 s** (2.5 Hz); **MOVE_T = 1.0 s** | This is the dominant lag, not the hardware. |

Rough end-to-end budget today for a hand move: camera ~17-33 ms + MediaPipe ~14 ms + tracker overlay/imshow (unmeasured, 5-15 ms) + follower poll 0-50 ms + MIN_PERIOD throttle 0-400 ms + deadband wait + 1000 ms time-profile move (the arm only fully arrives about 1 s after each command; with continuous retargeting it trails the hand by roughly 0.5-1 s). The sensing and transport chain is about 100 ms; the control side adds 0.5-1.4 s. Fix control first.

Side observations:
- Ranked fixes below are about the control policy. Even with the 16 ms latency timer left alone, the bus can take 50+ Hz of writes, because a SyncWrite of 4 goals is about 0.3 ms at 1 Mbaud and has no reply to wait for.
- In px100_hand_follow.py, `ok = bot.arm.set_ee_pose_components(...)` returns a tuple `(joint_list, bool)` in this Interbotix version, so `if ok:` is always true and the "unreachable" branch never runs. Use `_, ok = ...` or `joints, ok = ...`.
- `set_ee_pose_components` publishes a group command with waist = atan2(y, x) = 0, then `set_single_joint_position('waist')` publishes a second command. That is two messages (the first briefly commands waist to 0) and two sets of goal writes. Section 3, item 2 fixes this.
- `set_trajectory_time` only calls the Profile_Velocity service when moving_time changes, so a constant MOVE_T is fine; do not vary moving_time per command (each change is a blocking service call, several serial transactions).
- When I checked, `ps` showed an `[xs_sdk] <defunct>` zombie in the container (the driver had exited). Not my doing; just so you know it may need relaunching.

## 2. Research findings

### FTDI latency timer on macOS
- The U2D2 is an FTDI part. FTDI's default latency timer is 16 ms, valid range 1-255 ms, and FTDI notes 1 ms equals the USB frame time (so 1 ms is allowed but lightly discouraged). ([FTDI KB](https://www.ftdichip.com/Support/Knowledgebase/ft_setlatencytimer.htm))
- ROBOTIS documents the latency setting only for Windows (port Advanced properties) and Linux (`/sys/bus/usb-serial/devices/ttyUSB0/latency_timer`); the SDK default is LATENCY_TIMER 16 ms. ([U2D2 manual](https://emanual.robotis.com/docs/en/parts/interface/u2d2/), [DXL SDK FAQ](https://emanual.robotis.com/docs/en/software/dynamixel/dynamixel_sdk/faq/))
- macOS: I found no documented supported way to set the timer on Apple's built-in AppleUSBFTDI driver. Apple dev forum thread asking exactly this has no answer ([Apple forums](https://developer.apple.com/forums/thread/690306)); a Digilent user saw 16 ms on macOS and could not lower it even with FTDI's VCP driver and a modified Info.plist ([Digilent](https://forum.digilent.com/topic/19351-pmod-usbuart-latency-under-macos/)). One source claims a 2 ms default for stock 0403:6001 IDs on OS X ([BU note](https://www.bu.edu/neuroimaging/files/2022/01/Application-Note-for-User-on-Mac-or-Linux-v2.pdf)); your measured ~15 ms says that does not apply here.
- Options (all UNVERIFIED on your machine; I did not touch the U2D2):
  1. **FTDI D2XX** (`FT_SetLatencyTimer(handle, 2)`): works on macOS but D2XX needs exclusive access, so Apple's driver must be unloaded/bypassed (codeless-kext override per [TN2315](https://developer.apple.com/library/content/technotes/tn2315/_index.html), or `sudo kextunload` where SIP allows). Then pyserial no longer sees `/dev/cu.usbserial-*`; the bridge would have to be rewritten on D2XX (e.g. `ftd2xx` Python package). High effort.
  2. **pyftdi/libusb one-shot control request** (SET_LATENCY_TIMER, vendor request 0x09 on endpoint 0). It does not need to claim the interface, so it may work while the bridge holds the port; it might be reset by the Apple driver on the next open. Try with the bridge running:
     ```python
     # python -m pip install pyftdi   (needs libusb: brew install libusb)
     import usb.core
     d = usb.core.find(idVendor=0x0403, idProduct=0x6014)   # U2D2 is FT232H = 0x6014 (FT232R would be 0x6001)
     d.ctrl_transfer(0x40, 0x09, 2, 1, None)                # wValue=2 ms, wIndex=interface 1 (A)
     ```
     Risk: low (a control request), but device-open may be refused by macOS. Try it only when the arm is idle.
  3. Skip the problem: move the driver to Linux (below), where `echo 1 > latency_timer` just works.
- Reality check: lowering to 1-2 ms saves about 14 ms per read. Joint-state publishing could go back to 50-100 Hz. It does not speed up commands to the arm much, because commands are writes. It is worth doing only after the control-side fixes.

### Native / alternative stacks
- **Python Dynamixel SDK directly on the Mac, no ROS, no Docker, no socat** (`pip install dynamixel-sdk`; U2D2 shows as `/dev/cu.usbserial-*`). Your tracker and the arm control run in one process or two Mac processes. Removes socat, the TCP bridge, ROS DDS and IK service overhead. Bus cost per cycle with GroupSyncWrite of Goal_Position to 4 motors: ~0.3 ms. A GroupSyncRead of Present_Position is bounded below by the latency timer (~16 ms) unless the timer is lowered, so read at 5-10 Hz or not at all. Needs your own IK (the 2-link planar PX100 is closed-form, or `modern_robotics` from the Interbotix package; Interbotix uses it internally). Medium effort, best result. Needs bridge/driver stopped (U2D2 can only be opened by one process).
- **Linux VM with USB passthrough** (UTM/QEMU, VMware Fusion, Parallels all do USB passthrough on Intel Macs). Inside the VM `ftdi_sio` with latency_timer=1 gives the normal 1-3 ms cycle and the unmodified Interbotix stack runs with `ros2 launch ... `; hand data comes over TCP from the Mac. Medium effort, adds VM overhead but removes Docker and the bridge. Not benchmarked here.
- **Raspberry Pi / second Linux box** running only xs_sdk, with the tracker sending lines over the LAN (Wi-Fi adds a few ms; wired is better). Same benefits as the VM, and the most robust. Needs hardware.
- Docker Desktop cannot pass USB, which is why the bridge exists; the bridge itself costs ~0.2 ms, so replacing it only matters for the FTDI timer reason.

### Dynamixel / Interbotix control behaviour
- Time-based profile (Drive_Mode 1, already set for your arm): Profile_Velocity is the time to reach the goal in ms. Each new goal restarts a move of that duration, so with continuous retargeting the arm trails the target by about moving_time. 0.2-0.3 s gives about a 3-4x faster follow than 1.0 s. Profile_Acceleration must be less than Profile_Velocity (Interbotix: accel_time at most moving_time/2).
- Group command vs separate commands: `set_joint_positions([...], moving_time=..., blocking=False)` publishes one JointGroupCommand = one SyncWrite for all 4 joints, instead of a group write plus a single write.
- Reading fewer motors/less often: joint_states rate only affects the Python API for `capture_joint_positions` and your gripper calibration; hand following does not need it. Lowering to 10 Hz frees executor time so command callbacks are never queued behind a 16 ms read.

### Tracking and smoothing
- MediaPipe GPU delegate: not available in the Python `mp.solutions` API on macOS (GPU is C++/Android/iOS; Python Tasks on Linux only). Not worth pursuing. Complexity 0 is already the fastest; it takes 12-14 ms against a 33 ms camera frame time, so the camera, not MediaPipe, sets the frame rate.
- Smoothing: an EMA with a fixed alpha trades lag for jitter. The One Euro filter (Casiez et al., CHI 2012) gives low lag on fast moves and strong smoothing when still; a small velocity extrapolation lets the target lead the hand by roughly the arm lag.

## 3. Ranked improvements

Gain estimates are for end-to-end lag (time for the arm to catch up with a hand move) and command rate.

### 1. Shorter move time + faster command cadence in px100_hand_follow.py (restart: none for the driver/bridge; only the follow script)
- Gain: lag from ~1.0-1.4 s to ~0.3-0.5 s; command rate 2.5 Hz to ~20 Hz (8x).
- Effort: tiny (3 constants). Risk: low-medium. The arm moves faster and more abruptly; start with MOVE_T = 0.4 and keep the REACH range narrow. XL430 speed is no issue for these small deltas. Shoulder/elbow will jerk if the hand jitters, so do item 3 at the same time.
```python
MOVE_T   = 0.3            # was 1.0   (time-based profile, ms to reach each goal)
ACCEL_T  = 0.1            # must be <= MOVE_T/2
MIN_PERIOD = 0.05         # was 0.4   -> up to 20 Hz, matches joint_states/poll
# loop sleep stays 0.05, or lower to 0.02
DB_WAIST, DB_Z, DB_REACH = 0.015, 0.005, 0.004   # was 0.04 / 0.012 / 0.01 (deadbands add lag/quantisation)

bot = InterbotixManipulatorXS(..., moving_time=MOVE_T, accel_time=ACCEL_T)
```
If you do not want the extra service call at start, the constructor above sets them once. Do not pass a different moving_time per call.

### 2. One group command instead of ee_pose + waist single command (follow script only)
- Gain: halves arm messages and removes a transient waist-to-0 command; ~0-10 ms plus smoother motion. Effort: small. Risk: low.
```python
joints, ok = bot.arm.set_ee_pose_components(x=reach, z=z, execute=False)   # IK only, no motion
if ok:
    joints = list(joints); joints[0] = waist          # waist from hand x, IK waist is 0
    bot.arm.set_joint_positions(joints, moving_time=MOVE_T, blocking=False)
```
(`execute=False` returns the joint list and success flag; this also fixes the always-true `ok`.)

### 3. Latency-friendly smoothing: One Euro filter + lead (tracker or follow script)
- Gain: lets you run a short MOVE_T without jitter; effective perceived lag down another ~50-150 ms vs heavy EMA. Effort: small. Risk: low.
```python
import math, time
class OneEuro:
    def __init__(s, mincut=1.0, beta=0.02, dcut=1.0): s.mc, s.b, s.dc, s.x, s.dx, s.t = mincut, beta, dcut, None, 0.0, None
    @staticmethod
    def a(cut, dt): r = 2*math.pi*cut*dt; return r/(r+1)
    def __call__(s, x, t):
        if s.x is None: s.x, s.t = x, t; return x
        dt = max(t - s.t, 1e-3); s.t = t
        dx = (x - s.x)/dt; s.dx += s.a(s.dc, dt)*(dx - s.dx)
        cut = s.mc + s.b*abs(s.dx)
        s.x += s.a(cut, dt)*(x - s.x)
        return s.x
# one filter each for x, y, depth (and op). Tune: raise beta to cut lag on fast moves, lower mincut to kill jitter at rest.
# Optional lead: target = filtered + 0.15 * filter.dx   (roughly the arm lag in s)
```
Replace the hand-openness EMA (0.3) with it too, or at least raise EMA to 0.5-0.6 for less gripper lag.

### 4. Stop reading the bus as often (needs a driver restart)
- Gain: joint_states 20 Hz -> 10 Hz frees about 16 ms x 10 = 160 ms/s of serial time, so commands never wait behind a read; small latency win (<=16-30 ms worst case per command) and more stable motion. Effort: one number. Risk: low, but Interbotix `capture_joint_positions`/gripper calibration use joint_states (10 Hz is fine). Restart of xs_sdk required.
```yaml
joint_state_publisher:
  update_rate: 10      # in /root/px100_20hz.yaml, then relaunch xs_sdk
```
Also check that `Return_Delay_Time: 0` is applied (it is in the motor config) so replies are not delayed 500 us x N.

### 5. Lower the FTDI latency timer to 1-2 ms (no Docker change; may need a bridge restart if the Apple driver re-applies 16 ms on open)
- Gain: each serial read 15 ms -> 2-3 ms; joint_states could go back to 50+ Hz, per-service transactions faster. Effort: low to try (pyftdi control request above), high if D2XX is required. Risk: low for the control request; medium for kext/D2XX (needs SIP/driver changes, may break the pyserial bridge). Do it only after items 1-3 since reads are not what limits following. Also raise the dynamixel_sdk LATENCY_TIMER only if you are tuning timeouts; keep it at 100 ms timeout as now.

### 6. Tracker loop trimming (mac_hand_tracker.py; owned by another agent)
- Gain: 5-15 ms and fewer dropped frames; 30 fps is the camera cap and cannot be raised (all formats/backends measured at 29-30 fps). Effort: small. Risk: low.
  - Send the TCP message right after `hands.process` (it already is); draw overlay/imshow after, as it is. Move `draw_landmarks`, `putText` and `imshow` to every 2nd frame or to a separate display thread; the 720p frame draw and imshow costs several ms.
  - Request 640x480 (`cap.set(3,640); cap.set(4,480)`) to cut flip/cvtColor/imshow cost (MediaPipe itself does not speed up).
  - Set `sock.setsockopt(TCP_NODELAY, 1)` on the client sockets in the tracker (the bridge already does).
  - Keep good room light: macOS cameras halve fps in dim light via auto exposure (15 fps), which doubles capture latency.
  - `MIN_FRAMES = 4` costs 4 frames (~130 ms) on every hand re-entry; 2 is a reasonable trade.

### 7. Native Python Dynamixel SDK controller on the Mac (no ROS, Docker, socat or bridge)
- Gain: removes ROS service/DDS/IK overhead and 2 hops; with GroupSyncWrite only (no reads) 50-100 Hz of goals is possible even with the 16 ms timer; with the timer lowered, reads at 50 Hz too. Realistic improvement over items 1-3: ~20-50 ms. Effort: medium-high (re-implement 2-link IK, limits, gripper calibration, safe shutdown/sleep pose). Risk: medium (writing raw torque/limits; keep the Interbotix safety limits). Requires stopping the bridge and driver (the U2D2 can only be opened by one process).
```python
# pip install dynamixel-sdk
from dynamixel_sdk import PortHandler, PacketHandler, GroupSyncWrite, DXL_LOBYTE, DXL_LOWORD, DXL_HIBYTE, DXL_HIWORD
port = PortHandler('/dev/cu.usbserial-FT9BTJ1X'); port.openPort(); port.setBaudRate(1_000_000)
pk = PacketHandler(2.0)
gs = GroupSyncWrite(port, pk, 116, 4)           # Goal_Position, 4 bytes
# once: write Profile_Velocity (112) = 300 (ms, time-based) and Profile_Acceleration (108) = 100 to IDs 1-4
def send(goals):                                # dict id -> ticks (0..4095)
    gs.clearParam()
    for i, p in goals.items():
        gs.addParam(i, [DXL_LOBYTE(DXL_LOWORD(p)), DXL_HIBYTE(DXL_LOWORD(p)), DXL_LOBYTE(DXL_HIWORD(p)), DXL_HIBYTE(DXL_HIWORD(p))])
    gs.txPacket()                               # ~0.3 ms, no reply to wait for
```

### 8. Linux box or VM for the driver (xs_sdk only)
- Gain: all of item 5 for free (latency_timer 1 ms), joint_states back to 100 Hz, no bridge/socat; per-command path about 3-5 ms. Effort: medium (VM + USB passthrough) or needs a Raspberry Pi. Risk: low for the arm, some set-up risk. Requires stopping the current driver and bridge; tracker could keep sending TCP lines to the new host. Cannot be done inside Docker Desktop on macOS.

## 4. Restart summary

| Item | Driver restart | Bridge restart | Follow script restart | Tracker restart |
|---|---|---|---|---|
| 1 Shorter MOVE_T, faster cadence | no | no | yes | no |
| 2 Single group command | no | no | yes | no |
| 3 One Euro filter | no | no | yes (or tracker, if filtering there) | maybe |
| 4 joint_states 10 Hz | yes | no | no (needs reconnect) | no |
| 5 FTDI latency timer | no | maybe | no | no |
| 6 Tracker trimming | no | no | no | yes |
| 7 Native SDK controller | stops it | stops it | replaced | no |
| 8 Linux box/VM driver | replaced | replaced | edit host only | no |

## 5. Top 3 recommendations
1. Item 1: MOVE_T 0.3, ACCEL_T 0.1, MIN_PERIOD 0.05, smaller deadbands. Biggest win by far (about 1 s less lag, 8x more commands), no driver/bridge restart.
2. Items 2 and 3 together: one `set_joint_positions` group command with the IK solution (and fix the always-true `ok`), plus One Euro filtering, so the faster moves stay smooth.
3. Then, only if you still want more: lower the FTDI latency timer (item 5, try the pyftdi control request) or move the driver to a Linux box/VM (item 8). The hardware path (15 ms reads, 0.2 ms TCP) is a small part of the total lag.

Sources: [FTDI latency timer](https://www.ftdichip.com/Support/Knowledgebase/ft_setlatencytimer.htm), [Apple forum: AppleUSBFTDI latency](https://developer.apple.com/forums/thread/690306), [Apple TN2315](https://developer.apple.com/library/content/technotes/tn2315/_index.html), [Digilent macOS 16 ms](https://forum.digilent.com/topic/19351-pmod-usbuart-latency-under-macos/), [ROBOTIS U2D2](https://emanual.robotis.com/docs/en/parts/interface/u2d2/), [DXL SDK FAQ](https://emanual.robotis.com/docs/en/software/dynamixel/dynamixel_sdk/faq/), One Euro filter (Casiez, Roussel, Vogel, CHI 2012; https://gery.casiez.net/1euro/).
