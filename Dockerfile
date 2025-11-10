FROM osrf/ros:jazzy-desktop
SHELL ["/bin/bash","-lc"]
ENV DEBIAN_FRONTEND=noninteractive

# Paquetes del sistema (sin venv)
RUN apt-get update && apt-get install -y --no-install-recommends \
    python3-pip python3-colcon-common-extensions python3-colcon-ros \
    python3-serial python3-matplotlib \
    python3-opencv python3-numpy python3-pil python3-av python3-yaml \
    ros-jazzy-cv-bridge ros-jazzy-image-transport \
    iproute2 net-tools iputils-ping curl nano vim tree \
    xauth x11-apps ffmpeg libgl1 libglib2.0-0 \
 && rm -rf /var/lib/apt/lists/*

# No tocar pip/setuptools/wheel del sistema
ENV PIP_NO_CACHE_DIR=1
ENV PIP_BREAK_SYSTEM_PACKAGES=1

# Instalar djitellopy sin dependencias (ya las da APT)
RUN python3 -m pip install --no-deps djitellopy==2.5.0
# (si prefieres la versión git)
# RUN python3 -m pip install --no-deps "djitellopy @ git+https://github.com/damiafuentes/DJITelloPy.git"

# Workspace ROS2
WORKDIR /root/ros2_ws
RUN mkdir -p src
COPY ./src /root/ros2_ws/src

# (opcional) rosdep si tienes deps en package.xml
# RUN rosdep update && rosdep install --rosdistro jazzy --from-paths src -y

# Build (shebangs -> /usr/bin/python3)
RUN . /opt/ros/jazzy/setup.sh && colcon build --symlink-install

WORKDIR /root
ENTRYPOINT ["/ros_entrypoint.sh"]
CMD ["bash"]

