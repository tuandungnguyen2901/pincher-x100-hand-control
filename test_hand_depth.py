import math, random, types
from hand_depth import *

def synth(scale, rot=0.0, pitch=0.0, cx=0.5, cy=0.5, w=640, h=480):
    """Planar hand template (metres-ish units) scaled by 'scale' (~ 1/distance), rotated in-plane."""
    # wrist (0,0) -> middle MCP ~9.5cm, palm width index->pinky ~ 8cm
    T = {0:(0.0,0.0),5:(-0.035,-0.09),9:(0.0,-0.095),13:(0.03,-0.09),17:(0.055,-0.08)}
    lm = [types.SimpleNamespace(x=cx, y=cy, z=0.0) for _ in range(21)]
    c, s = math.cos(rot), math.sin(rot)
    for i,(px,py) in T.items():
        py2 = py*math.cos(pitch)       # pitch foreshortens y
        rx, ry = px*c - py2*s, px*s + py2*c
        lm[i] = types.SimpleNamespace(x=cx + rx*scale, y=cy + ry*scale*w/h, z=py*(1-math.cos(pitch))*scale*0.5)
    return lm

W, H = 640, 480
# scale such that 0.095 m segment at distance D: size_frac = 0.095*0.785/D ; x coord = rx*scale -> frac of width
scale_of = lambda D: 0.785/D
dists = [1.3, 1.1, 0.8, 0.6, 0.45, 0.35, 0.25]
# 1) monotonic
outs = []
for D in dists:
    e = HandDepth(); t = 0
    for i in range(60):
        d = e.update(synth(scale_of(D), cx=0.5, cy=0.5), W, H, t=t); t += 1/30
    outs.append(d)
print('dist', dists); print('depth', [round(o,3) for o in outs])
assert all(b >= a for a, b in zip(outs, outs[1:])) and outs[0] == 0.0 and outs[-1] == 1.0
# 2) rotation invariance (in-plane) at fixed distance
sz = [hand_size_px(synth(scale_of(0.5), rot=r), W, H) for r in [i*math.pi/6 for i in range(12)]]
spread = (max(sz)-min(sz))/min(sz); print('rot spread %.3f' % spread); assert spread < 0.02
# 3) moderate out-of-plane tilt (30 deg) changes size < 12%
base = hand_size_px(synth(scale_of(0.5)), W, H)
tilt = hand_size_px(synth(scale_of(0.5), pitch=math.radians(30)), W, H)
print('tilt30 change %.3f' % (tilt/base-1)); assert abs(tilt/base-1) < 0.12
# 4) noise robustness + hysteresis: jitter must not move output much
random.seed(1); e = HandDepth(); t=0; o=[]
for i in range(150):
    lm = synth(scale_of(0.45)); 
    for p in lm: p.x += random.gauss(0,0.002); p.y += random.gauss(0,0.002)
    o.append(e.update(lm, W, H, t=t)); t += 1/30
print('jitter output range', round(min(o[30:]),3), round(max(o[30:]),3)); assert max(o[30:])-min(o[30:]) < 0.08
# 5) calibration
e = HandDepth(); e.calibrate_begin('near')
for i in range(60): e.update(synth(scale_of(0.3)), W, H, t=i/30)
e.calibrate_end(); e.calibrate_begin('far')
for i in range(60): e.update(synth(scale_of(0.8)), W, H, t=i/30)
e.calibrate_end(); e.reset()
d = [e.update(synth(scale_of(D)), W, H, t=10+i/30) for D in (0.8,)*40+(0.3,)*40 for i in [0]]
print('calib ends', d[0], d[-1]); assert d[0] == 0.0 and d[-1] == 1.0
# 6) mapping + parse
assert depth01_to_reach_x(0)==0.10 and abs(depth01_to_reach_x(1)-0.22)<1e-9 and depth01_to_reach_x(2)==0.22
assert parse_line('0.5 0.5 0.3')==(0.5,0.5,0.3,None) and parse_line('0.5 0.5 0.3 0.7')[3]==0.7 and parse_line('none') is None
# 7) planar reachability sanity (assumed link geometry, wrist pitch free)
L1, L2, L3, zs = 0.1006, 0.1, 0.109, 0.0893
def reach(x, z):
    for k in range(-90, 91, 3):
        a = math.radians(k); wx, wz = x-L3*math.cos(a), z-zs-L3*math.sin(a)
        r = math.hypot(wx, wz)
        if abs(L1-L2) < r < L1+L2-0.005: return True
    return False
bad = [(x,z) for x in (0.10,0.14,0.18,0.22) for z in (0.08,0.12,0.18,0.25) if not reach(x,z)]
print('unreachable corners (assumed geometry):', bad)
print('ALL OK')
