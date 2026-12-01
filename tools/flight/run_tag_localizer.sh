#!/bin/bash
# Runs the AprilTag localiser ONBOARD, inside the drone's ros2-mavros container,
# reading the camera over the drone's local middleware so the position estimate
# never crosses Wi-Fi. It publishes /dd24/tag_pose, which the controller consumes.
# Runs in the foreground until Ctrl-C.
#
# Thread caps (OMP/OpenBLAS) and subpixel refinement are baked into the node, so
# it holds to about half a core at ~12 Hz and leaves the Pi for the flight stack.
#
# Usage: tools/flight/run_tag_localizer.sh [extra tag_localizer args]
H=${DRONE:-duckie@duckiedrone01.local}
D=$(dirname "$(readlink -f "$0")")
PKG="$D/../../src/duckiedrone_dd24"
scp -q "$PKG/duckiedrone_dd24/tag_localizer.py" "$PKG/config/tag_localizer.yaml" $H:/tmp/ || exit 1
ssh -t $H "docker cp /tmp/tag_localizer.py ros2-mavros:/tmp/tag_localizer.py && \
  docker cp /tmp/tag_localizer.yaml ros2-mavros:/tmp/tag_localizer.yaml && \
  docker exec -it ros2-mavros bash -lc 'source /opt/ros/*/setup.bash; \
    python3 /tmp/tag_localizer.py --ros-args --params-file /tmp/tag_localizer.yaml \
    -p publish_debug:=false $*'"
