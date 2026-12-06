"""Log PX100 joint state (2 Hz) + driver errors to /root/me5250_ws/px100_state.log"""
import time, subprocess, rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
rclpy.init(); n = Node('px100_monitor'); last = {}
n.create_subscription(JointState, '/px100/joint_states', lambda m: last.update(zip(m.name, m.position)), 10)
f = open('/root/me5250_ws/px100_state.log', 'a', buffering=1); seen = 0
while rclpy.ok():
    rclpy.spin_once(n, timeout_sec=0.5)
    errs = open('/tmp/xsarm.log').read().count('Failed to read')
    f.write(f"{time.strftime('%H:%M:%S')} " + ' '.join(f'{k}={v:+.2f}' for k, v in last.items()) + f" read_errors={errs}\n")
    time.sleep(0.5)
