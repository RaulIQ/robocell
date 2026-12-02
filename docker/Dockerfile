FROM ros:jazzy-ros-base

ARG DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-rviz2 ros-jazzy-robot-state-publisher ros-jazzy-xacro \
      ros-jazzy-cv-bridge ros-jazzy-rmw-cyclonedds-cpp ros-jazzy-teleop-twist-keyboard \
      ros-jazzy-joint-state-publisher-gui ros-jazzy-robot-localization \
      ros-jazzy-slam-toolbox ros-jazzy-nav2-map-server \
      ros-jazzy-navigation2 ros-jazzy-nav2-rviz-plugins ros-jazzy-twist-mux \
      ros-jazzy-tf2-geometry-msgs ros-jazzy-depthimage-to-laserscan \
      ros-jazzy-image-proc ros-jazzy-depth-image-proc \
      ros-jazzy-rtabmap-slam ros-jazzy-rtabmap-odom ros-jazzy-rtabmap-sync ros-jazzy-rtabmap-util \
      ros-jazzy-ament-cmake ros-jazzy-laser-geometry g++ cmake \
      python3-pip python3-venv python3-opencv python3-numpy python3-colcon-common-extensions python3-tk \
      socat iproute2 gh git \
      libgl1 libegl1 libglfw3 libosmesa6 \
    && rm -rf /var/lib/apt/lists/*

RUN echo "source /opt/ros/jazzy/setup.bash" >> /etc/bash.bashrc
RUN install -d -o ubuntu -g ubuntu /opt/venv
USER ubuntu

RUN python3 -m venv --system-site-packages /opt/venv \
    && /opt/venv/bin/pip install --no-cache-dir --upgrade pip
ENV PATH=/opt/venv/bin:$PATH

RUN pip install --no-cache-dir \
      "numpy<2" mujoco==3.16.0 matplotlib==3.10.8 opencv-python==4.10.0.84 pymodbus pyserial transitions py_trees

COPY pyproject.toml /opt/robocell/pyproject.toml
RUN pip install --no-cache-dir --group /opt/robocell/pyproject.toml:dev
RUN echo /ws/typings > "$(python -c 'import sysconfig; print(sysconfig.get_path("purelib"))')/robocell-typings.pth"

WORKDIR /ws
