"""First motion test for the PincherX-100 (works in simulation and on hardware).

Start the arm first (in another terminal):
  sim:      ros2 launch interbotix_xsarm_control xsarm_control.launch.py robot_model:=px100 use_sim:=true
  hardware: ros2 launch interbotix_xsarm_control xsarm_control.launch.py robot_model:=px100
Then run:  python3 px100_test.py
"""
from interbotix_common_modules.common_robot.robot import robot_shutdown, robot_startup
from interbotix_xs_modules.xs_robot.arm import InterbotixManipulatorXS


def main():
    bot = InterbotixManipulatorXS(robot_model='px100', group_name='arm', gripper_name='gripper')
    robot_startup()

    bot.arm.go_to_home_pose()
    bot.arm.set_ee_pose_components(x=0.18, z=0.15)   # small move in front of the base
    bot.gripper.release()
    bot.gripper.grasp()
    bot.arm.set_single_joint_position('waist', 0.5)  # rotate base ~29 degrees
    bot.arm.set_single_joint_position('waist', 0.0)
    bot.arm.go_to_home_pose()
    bot.arm.go_to_sleep_pose()                       # always finish in sleep pose

    robot_shutdown()


if __name__ == '__main__':
    main()
