# K.A.R.R. ROS 2 Jazzy dev image (Ubuntu 24.04). Multi-arch: builds natively on amd64 and arm64
# (x86 laptops, Apple Silicon, Jetson). No platform is pinned; Docker picks the host's.
# Official ros:jazzy-ros-base is multi-arch; osrf/ros:jazzy-desktop is amd64 only, so desktop is added via apt.
FROM ros:jazzy-ros-base

ARG USERNAME=ubuntu
ARG USER_UID=1000
ARG USER_GID=1000
ENV DEBIAN_FRONTEND=noninteractive \
    ROS_DISTRO=jazzy

# tigervnc/novnc/fluxbox: browser GUI for hosts without a usable X server (macOS)
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-desktop \
      ros-jazzy-xacro \
      ros-jazzy-robot-state-publisher \
      ros-jazzy-joint-state-publisher \
      ros-jazzy-joint-state-publisher-gui \
      ros-jazzy-urdf-tutorial \
      ros-jazzy-urdf-launch \
      ros-jazzy-urdfdom-py \
      ros-jazzy-ros-gz \
      ros-jazzy-gz-ros2-control \
      ros-jazzy-ros2-control \
      ros-jazzy-ros2-controllers \
      ros-jazzy-teleop-twist-keyboard \
      ros-jazzy-rmw-zenoh-cpp \
      python3-pytest \
      liburdfdom-tools \
      python3-colcon-common-extensions \
      python3-rosdep \
      python3-numpy python3-matplotlib python3-scipy python3-pil python3-shapely \
      mesa-utils \
      tigervnc-standalone-server novnc python3-websockify fluxbox xterm \
      sudo git nano less bash-completion \
    && rm -rf /var/lib/apt/lists/*

# Ubuntu 24.04 images ship an 'ubuntu' user with uid/gid 1000. Remap it to the host user so files written
# into the bind-mounted repo keep the right owner on Linux hosts (dev.sh passes your uid/gid).
RUN if [ "${USER_GID}" != "1000" ]; then groupmod -o -g ${USER_GID} ${USERNAME}; fi \
    && if [ "${USER_UID}" != "1000" ]; then usermod -o -u ${USER_UID} ${USERNAME}; fi \
    && echo "${USERNAME} ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/${USERNAME} \
    && chmod 0440 /etc/sudoers.d/${USERNAME} \
    && mkdir -p /home/${USERNAME}/ros2_ws/src \
    && chown -R ${USER_UID}:${USER_GID} /home/${USERNAME}

# Windows/WSL GPU only (WSL_MESA=1, set by dev.ps1 and by dev.sh inside WSL): Ubuntu's Mesa 25.2 leaks 50-280 MB/min
# in Gazebo's ogre2 sensor rendering through the D3D12 driver; Mesa 26.3 from the kisak PPA doesn't (measured on a
# laptop RTX 3070 Ti: 0 MB/min, RTF 1.00, identical camera images). Native Linux keeps Ubuntu's Mesa (NVIDIA hosts use
# the NVIDIA GL driver anyway). amd64 only: the PPA has no arm64 builds. Own layer, so toggling it is a quick rebuild.
ARG WSL_MESA=0
RUN if [ "${WSL_MESA}" = 1 ] && [ "$(dpkg --print-architecture)" = amd64 ]; then \
      apt-get update && apt-get install -y --no-install-recommends software-properties-common gpg-agent \
      && add-apt-repository -y ppa:kisak/kisak-mesa && apt-get update \
      && apt-get install -y --only-upgrade libgl1-mesa-dri libglx-mesa0 libegl-mesa0 libgbm1 mesa-libgallium \
      && rm -rf /var/lib/apt/lists/*; \
    fi

COPY ws-env.sh /usr/local/bin/ws-env
COPY entrypoint.sh /usr/local/bin/karr-entrypoint
RUN sed -i 's/\r$//' /usr/local/bin/ws-env /usr/local/bin/karr-entrypoint \
    && chmod 0755 /usr/local/bin/ws-env /usr/local/bin/karr-entrypoint \
    && echo 'source /usr/local/bin/ws-env' >> /home/${USERNAME}/.bashrc

USER ${USERNAME}
WORKDIR /home/${USERNAME}/ros2_ws
RUN rosdep update --rosdistro jazzy || true

ENTRYPOINT ["/usr/local/bin/karr-entrypoint"]
CMD ["sleep", "infinity"]
