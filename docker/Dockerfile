FROM osrf/ros:humble-desktop
RUN apt-get update && apt-get install -y --no-install-recommends python3-pip python3-colcon-common-extensions && rm -rf /var/lib/apt/lists/*
WORKDIR /ws
COPY . /ws
RUN . /opt/ros/humble/setup.sh && colcon build --symlink-install
SHELL ["/bin/bash","-c"]
CMD source /opt/ros/humble/setup.bash && source /ws/install/setup.bash && \ 
    ros2 run mm_fusion sim_multisensor --ros-args -p rate:=10 -p targets:=4 -p noise:=0.2 &     ros2 launch mm_fusion fusion.launch.py
