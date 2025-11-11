
#### 


source /home/mdsaifahmad/ws/franka/install/setup.bash

ros2 launch moveit_wrapper pickplace.launch.xml demo:=True

ros2 service call /execute_activity example_interfaces/srv/Trigger "{}"

ros2 service call /go_home example_interfaces/srv/Trigger "{}"

ros2 service call /open_gripper example_interfaces/srv/Trigger {}

ros2 service call /close_gripper example_interfaces/srv/Trigger {}

ros2 service call /plan_pose example_interfaces/srv/Trigger "{}"

ros2 service call /plan_cartesian example_interfaces/srv/Trigger "{}"
