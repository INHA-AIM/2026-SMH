# ROS 2 Humble / Jammy, Gazebo Classic and camera rendering under virtual X.
FROM ros:humble@sha256:afb40d6be65331c20a114d4e229a7ef099fed1b17bf6370daee193514b32aa16
ARG UBUNTU_MIRROR=https://mirror.kakao.com/ubuntu
ENV LANG=C.UTF-8 LC_ALL=C.UTF-8
RUN --mount=type=cache,target=/var/cache/apt,sharing=locked \
    set -eu; \
    rm -f /etc/apt/apt.conf.d/docker-clean; \
    sed -i "s|http://archive.ubuntu.com/ubuntu|$UBUNTU_MIRROR|g; s|http://security.ubuntu.com/ubuntu|$UBUNTU_MIRROR|g" /etc/apt/sources.list; \
    echo 'Acquire::Retries "8";' > /etc/apt/apt.conf.d/80-retries; \
    for i in 1 2 3 4; do apt-get update -o APT::Update::Error-Mode=any -qq && break; test "$i" -lt 4; sleep 2; done; \
    DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
      build-essential ca-certificates curl git python3-colcon-common-extensions \
      python3-numpy python3-opencv python3-pip python3-flask python3-pytest python3-smbus2 \
      libgl1-mesa-dri libgl1-mesa-glx libglvnd0 libegl1 libglx0 mesa-utils \
      ros-humble-cv-bridge ros-humble-robot-state-publisher ros-humble-xacro \
      ros-humble-gazebo-ros-pkgs gazebo xvfb xauth v4l-utils \
      x11-apps x11-utils xdotool wmctrl; \
    rm -rf /var/lib/apt/lists/*
WORKDIR /workspace
RUN echo 'source /opt/ros/humble/setup.bash' >> /etc/bash.bashrc
CMD ["/bin/bash"]
