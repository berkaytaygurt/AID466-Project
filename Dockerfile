FROM osrf/ros:humble-desktop-full@sha256:1db1e4e941d4f77fab55bcd479158a75273329335e86ec468bff280859e8178c

SHELL ["/bin/bash", "-c"]
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
    build-essential ros-humble-gazebo-dev ros-humble-rclcpp \
    ros-humble-gazebo-ros-pkgs ros-humble-cv-bridge \
    ros-humble-robot-state-publisher ros-humble-xacro \
    python3-colcon-common-extensions python3-opencv python3-matplotlib \
    python3-transforms3d python3-tk python3-pil.imagetk \
    ffmpeg xvfb xauth x11-utils mesa-utils \
    && rm -rf /var/lib/apt/lists/*

ARG USER_UID=1000
ARG USER_GID=1000
RUN groupadd --gid "${USER_GID}" ros \
    && useradd --uid "${USER_UID}" --gid "${USER_GID}" --create-home --shell /bin/bash ros \
    && mkdir -p /home/ros/ros2_ws \
    && chown ros:ros /home/ros/ros2_ws
COPY entrypoint.sh /usr/local/bin/aid-entrypoint
RUN chmod +x /usr/local/bin/aid-entrypoint \
    && echo 'source /opt/ros/humble/setup.bash; [ ! -f ~/ros2_ws/install/setup.bash ] || source ~/ros2_ws/install/setup.bash' >> /home/ros/.bashrc
ENV HOME=/home/ros
USER ros
WORKDIR /home/ros/ros2_ws
ENTRYPOINT ["/usr/local/bin/aid-entrypoint"]
CMD ["sleep", "infinity"]
