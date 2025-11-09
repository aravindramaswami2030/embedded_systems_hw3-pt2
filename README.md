ros2 launch moveit_wrapper pickplace.launch.xml demo:=True

ros2 service call /execute_activity example_interfaces/srv/Trigger "{}"

ros2 service call /go_home example_interfaces/srv/Trigger "{}"