How to use the jetsons camera 

1. On laptop

ssh -L 5901:localhost:5901 rover@jetson.local

Leave window open

2. On jetson

vncserver :1 -localhost yes -geometry 1600x900 -depth 24


3. In same window

ros2 launch orbbec_camera gemini_330_series.launch.py

Keep open

4. On laptop in a VNC viewer, enter

localhost:5901

5. In the VNC viewer, open terminal and run

rivz2
