import time
from interbotix_common_modules.common_robot.robot import robot_shutdown, robot_startup
from interbotix_xs_modules.xs_robot.arm import InterbotixManipulatorXS
bot = InterbotixManipulatorXS(robot_model='px100', robot_name='px100', group_name='arm', gripper_name='gripper')
robot_startup()
core = bot.core
names = ['waist', 'shoulder', 'elbow', 'wrist_angle']
cur = [core.joint_states.position[core.js_index_map[n]] for n in names]
print('present', [round(c, 3) for c in cur], flush=True)
bot.arm.set_joint_positions(cur, moving_time=1.0, blocking=False)    # goal = present (torque still off)
time.sleep(1.5)
core.robot_torque_enable('group', 'arm', True)
time.sleep(1.5)
now = [core.joint_states.position[core.js_index_map[n]] for n in names]
print('after torque on', [round(c, 3) for c in now], flush=True)
robot_shutdown()
