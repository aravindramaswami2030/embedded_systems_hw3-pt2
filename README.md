
# ME495 Embedded Systems Homework 4 Part 2
Authors: Aravind, Saif, Rob, Florian

This package allows you to pick up an object and place it at a different location, using a Franka robot. It is possible to add obstacles, the robot will plan accordingly. This task can be done in a simulation or on a real robot.

## Quickstart

1. Here is a video of the manipulation in simulation:

    https://github.com/user-attachments/assets/3241c241-6a89-45d0-b323-16e4af0f670b


2. Here is a video of the robot in the real world performing the task:

    https://github.com/user-attachments/assets/5ff618c3-23b7-4f19-8c2c-668e65986447


## Simulation:

1. To launch the simulation, run the following command:

    `ros2 launch moveit_wrapper pickplace.launch.xml demo:=True`

2. To start the task:

    `ros2 service call /execute_activity example_interfaces/srv/Trigger`

Note:
The initial pose of the object and its destination can be modified. Same applied to the obstacle. Their definition lives under config/myscene.yaml

## Real world:

1. SSH onto the robot station and run the command:

    `ros2 launch franka_fer_moveit_config real.launch.py use_rviz:=false robot_ip:=panda0.robot`

2. On your computer, run the command:

    `ros2 launch moveit_wrapper pickplace.launch.xml demo:=False`

3. To start the task:

    `ros2 service call /execute_activity example_interfaces/srv/Trigger`


## Additional command for testing:

`ros2 service call /go_home example_interfaces/srv/Trigger`

`ros2 service call /open_gripper example_interfaces/srv/Trigger`

`ros2 service call /close_gripper example_interfaces/srv/Trigger`

`ros2 service call /plan_pose example_interfaces/srv/Trigger`

`ros2 service call /plan_cartesian example_interfaces/srv/Trigger`