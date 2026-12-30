How to start the control/camera interface
(No particular order)

1. 
rover@pi:~$ source ~/rover-testbed/ros2_ws/install/setup.bash
rover@pi:~$ ros2 run rover_motor_bridge motor_bridge

2. 
rover@pi:~$ ros2 launch rosbridge_server rosbridge_websocket_launch.xml

3. 
rover@jetson:~$ ros2 launch orbbec_camera gemini_330_series.launch.py

4. 
rover@jetson:~$ ros2 run web_video_server web_video_server

5. 
Open the .html on laptop

