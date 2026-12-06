# syntax=docker/dockerfile:1
# ROS 2 Humble + Interbotix X-Series arm packages (PincherX-100)
# The GUI (RViz, Gazebo, terminals) runs in a desktop you open in your web browser,
# so no X server / XQuartz / WSLg setup is needed: http://localhost:6080
#
# ros:humble-ros-base is an official multi-arch image (amd64 + arm64), so Apple Silicon
# Macs build and run natively instead of under slow x86 emulation.
FROM ros:humble-ros-base

ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-c"]

# ROS desktop (RViz etc.), MoveIt, ros2_control, Gazebo Classic, plus a lightweight
# XFCE desktop served over noVNC so the GUI works from any host OS.
RUN apt-get update && apt-get install -y --no-install-recommends \
      git nano python3-pip python3-colcon-common-extensions python3-rosdep \
      ros-humble-desktop \
      ros-humble-moveit \
      ros-humble-ros2-control ros-humble-ros2-controllers \
      ros-humble-gazebo-ros-pkgs ros-humble-gazebo-ros2-control \
      ros-humble-joint-state-publisher-gui \
      xfce4 xfce4-terminal dbus-x11 \
      tigervnc-standalone-server novnc websockify \
      mesa-utils libgl1-mesa-dri \
    && ln -sf /usr/share/novnc/vnc.html /usr/share/novnc/index.html \
    && rm -rf /var/lib/apt/lists/*

# Python helpers used by the Interbotix Python API (modern_robotics is handy for this course too)
RUN pip3 install modern_robotics transforms3d

# Interbotix source code (humble branches)
WORKDIR /root/interbotix_ws/src
RUN git clone -b humble https://github.com/Interbotix/interbotix_ros_core.git && \
    git clone -b humble https://github.com/Interbotix/interbotix_ros_manipulators.git && \
    git clone -b humble https://github.com/Interbotix/interbotix_ros_toolboxes.git && \
    cd interbotix_ros_core && git submodule update --init --recursive

# Interbotix ships some folders (including the X-Series driver and messages) with
# COLCON_IGNORE files that their install script normally deletes. Remove them all,
# then re-ignore any leftover ROS 1 (catkin) packages, and skip camera/perception
# and Raspberry Pi packages (not needed for PX100 basics).
RUN find . -name COLCON_IGNORE -delete && \
    for pxml in $(grep -rlE --include=package.xml '<buildtool_depend>\s*catkin' .); do \
      d="$(dirname "$pxml")"; echo "Ignoring ROS 1 package: $d"; touch "$d/COLCON_IGNORE"; \
    done && \
    find . -maxdepth 4 -type d \( -name '*perception*' -o -name '*rpi*' -o -name '*landmark*' \) \
      -exec touch {}/COLCON_IGNORE \; && \
    echo "Core packages found:" && \
    colcon list --names-only | grep -E 'interbotix_xs_msgs|interbotix_xs_sdk'

# Dependencies + build
WORKDIR /root/interbotix_ws
RUN apt-get update && rosdep update && \
    rosdep install --from-paths src --ignore-src -r -y && \
    rm -rf /var/lib/apt/lists/*
# Build the message packages first (some Interbotix packages don't declare
# this dependency, so colcon may otherwise build them in the wrong order)
RUN source /opt/ros/humble/setup.bash && \
    colcon build --symlink-install --packages-up-to interbotix_xs_msgs && \
    source install/setup.bash && \
    colcon build --symlink-install

# Source everything automatically in every shell
RUN echo "source /opt/ros/humble/setup.bash" >> /root/.bashrc && \
    echo "source /root/interbotix_ws/install/setup.bash" >> /root/.bashrc && \
    echo "[ -f /root/me5250_ws/install/setup.bash ] && source /root/me5250_ws/install/setup.bash" >> /root/.bashrc && \
    echo "export ROS_DOMAIN_ID=\${ROS_DOMAIN_ID:-42}" >> /root/.bashrc

# Software OpenGL: works identically on every host (no GPU passthrough on Mac/Windows)
ENV LIBGL_ALWAYS_SOFTWARE=1 \
    DISPLAY=:1 \
    VNC_RESOLUTION=1600x900

# Start script: virtual display -> XFCE desktop -> noVNC on port 6080
COPY <<'EOF' /usr/local/bin/start-desktop.sh
#!/bin/bash
set -e
rm -f /tmp/.X1-lock /tmp/.X11-unix/X1
Xtigervnc :1 -geometry "${VNC_RESOLUTION}" -depth 24 \
  -SecurityTypes None -localhost yes -AlwaysShared &
sleep 2
dbus-launch --exit-with-session startxfce4 >/tmp/xfce.log 2>&1 &
echo "=============================================="
echo " Desktop ready: open http://localhost:6080"
echo "=============================================="
exec websockify --web /usr/share/novnc 6080 localhost:5901
EOF
# Strip Windows line endings in case the Dockerfile was saved with CRLF
RUN sed -i 's/\r$//' /usr/local/bin/start-desktop.sh && chmod +x /usr/local/bin/start-desktop.sh

WORKDIR /root/me5250_ws
EXPOSE 6080
CMD ["/usr/local/bin/start-desktop.sh"]
