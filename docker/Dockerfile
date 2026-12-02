FROM osrf/ros:humble-desktop

ARG DEBIAN_FRONTEND=noninteractive
ARG USERNAME=dev
ARG USER_UID=1000
ARG USER_GID=1000

RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-humble-gazebo-ros-pkgs \
      ros-humble-cv-bridge \
      ros-humble-rqt-image-view \
      ros-humble-rqt-plot \
      ros-humble-rqt-reconfigure \
      ros-humble-teleop-twist-keyboard \
      ros-humble-joint-state-publisher-gui \
      ros-humble-robot-state-publisher \
      python3-colcon-common-extensions \
      python3-numpy python3-opencv python3-serial python3-pytest \
      mesa-utils x11-apps nano sudo \
    && rm -rf /var/lib/apt/lists/*

RUN groupadd --gid ${USER_GID} ${USERNAME} \
    && useradd --uid ${USER_UID} --gid ${USER_GID} -m -s /bin/bash ${USERNAME} \
    && echo "${USERNAME} ALL=(root) NOPASSWD:ALL" > /etc/sudoers.d/${USERNAME} \
    && chmod 0440 /etc/sudoers.d/${USERNAME} \
    && usermod -aG video ${USERNAME}

RUN echo 'source /opt/ros/humble/setup.bash' >> /home/${USERNAME}/.bashrc \
    && echo '[ -f /usr/share/gazebo/setup.sh ] && source /usr/share/gazebo/setup.sh' >> /home/${USERNAME}/.bashrc \
    && echo '[ -f /ws/install/setup.bash ] && source /ws/install/setup.bash' >> /home/${USERNAME}/.bashrc

USER ${USERNAME}
WORKDIR /ws
CMD ["bash"]
