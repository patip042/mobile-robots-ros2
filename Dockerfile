# syntax=docker/dockerfile:1
FROM tiryoh/ros2-desktop-vnc:jazzy

RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
    python3-venv python3-colcon-common-extensions \
    ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-ros2-control \
    ros-jazzy-ros2-controllers ros-jazzy-xacro ros-jazzy-rviz2 \
    ros-jazzy-robot-state-publisher ros-jazzy-joint-state-publisher-gui \
    ros-jazzy-rosbag2-py ros-jazzy-teleop-twist-keyboard ros-jazzy-rqt-tf-tree

RUN /usr/bin/python3 -m venv /opt/mobile-lab-venv && \
    /opt/mobile-lab-venv/bin/pip install --no-cache-dir \
    jupyterlab ipykernel ipywidgets numpy pandas scipy matplotlib PyYAML lark

COPY src/ /opt/mobile_lab_ws/src/
RUN /bin/bash -ec 'cd /opt/mobile_lab_ws && source /opt/ros/jazzy/setup.bash && \
    colcon build --packages-up-to mobile_lab --cmake-args -DBUILD_TESTING=OFF -DPython3_EXECUTABLE=/usr/bin/python3 && \
    source install/setup.bash && ros2 launch mobile_lab robot.launch.py --show-args && \
    test -x install/mobile_lab_description/lib/mobile_lab_description/wheel_command_validator.py && \
    /opt/mobile-lab-venv/bin/python -c "import rclpy, scipy, ipywidgets; from sensor_msgs.msg import JointState"'

RUN sed -i '$a source /opt/mobile_lab_ws/install/setup.bash' /etc/bash.bashrc
ENV USER=ubuntu

COPY <<EOF /etc/xdg/autostart/mobile-lab-jupyter.desktop
[Desktop Entry]
Type=Application
Name=Mobile Lab JupyterLab
Exec=/bin/bash -c "source /opt/mobile_lab_ws/install/setup.bash && source /opt/mobile-lab-venv/bin/activate && cd /opt/mobile_lab_ws/notebooks && exec jupyter lab --ip=127.0.0.1 --port=8888 --no-browser --ServerApp.port_retries=0"
Terminal=false
EOF
