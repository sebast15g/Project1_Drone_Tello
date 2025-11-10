FROM osrf/ros:jazzy-desktop
SHELL ["/bin/bash","-lc"]
ENV DEBIAN_FRONTEND=noninteractive

# Dependencias del sistema para ROS y vision
RUN apt-get update && apt-get install -y --no-install-recommends \
    python3-pip python3-colcon-common-extensions python3-colcon-ros \
    python3-opencv python3-numpy \
    ros-jazzy-cv-bridge ros-jazzy-image-transport \
    ffmpeg libgl1 libglib2.0-0 \
    curl nano vim tree iputils-ping iproute2 \
 && rm -rf /var/lib/apt/lists/*

# Configuracion de pip del sistema
ENV PIP_NO_CACHE_DIR=1
ENV PIP_BREAK_SYSTEM_PACKAGES=1

# Cliente Tello sin dependencias extras
RUN python3 -m pip install --no-deps djitellopy==2.5.0

# Preparar workspace ROS2
WORKDIR /root/ros2_ws
RUN mkdir -p src
COPY ./src /root/ros2_ws/src

# Construir paquetes con colcon
RUN . /opt/ros/jazzy/setup.sh && colcon build --symlink-install

WORKDIR /root
ENTRYPOINT ["/ros_entrypoint.sh"]
CMD ["bash"]

