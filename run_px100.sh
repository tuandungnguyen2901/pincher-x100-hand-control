#!/usr/bin/env bash
# Start the PX100 ROS 2 Humble container with USB (arm) and display (RViz) access.
# Open more terminals into the same container with:  docker exec -it px100 bash

# Pick your own number (0-101) so you don't see your peers' robots on the same network
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-42}

mkdir -p "$HOME/me5250_ws"
xhost +local:docker > /dev/null

docker run -it --rm \
  --name px100 \
  --net=host --ipc=host --privileged \
  -v /dev:/dev \
  -e DISPLAY="$DISPLAY" \
  -e QT_X11_NO_MITSHM=1 \
  -e ROS_DOMAIN_ID="$ROS_DOMAIN_ID" \
  -v /tmp/.X11-unix:/tmp/.X11-unix \
  -v "$HOME/me5250_ws":/root/me5250_ws \
  px100-humble
  
# To run additional instances of the docker container: docker exec -it px100 bash
