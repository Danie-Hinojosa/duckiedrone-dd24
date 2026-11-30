#!/bin/bash
# Runs the lateral ToF driver inside the drone's ros2-mavros container.
# Usage: tools/run_lateral_tof.sh [lateral_tof.py args]
#   e.g.: run_lateral_tof.sh --identify        map each bus to a side
#         run_lateral_tof.sh                   publish /dd24/tof/*
#         run_lateral_tof.sh --ros-args -p 'names:=[front,right,back,left]'
H=${DRONE:-duckie@duckiedrone01.local}
D=$(dirname "$(readlink -f "$0")")
scp -q "$D/../src/duckiedrone_dd24/duckiedrone_dd24/lateral_tof.py" $H:/tmp/ || exit 1
ssh -t $H "docker cp /tmp/lateral_tof.py ros2-mavros:/tmp/lateral_tof.py && \
  docker exec -it ros2-mavros bash -lc 'source /opt/ros/*/setup.bash; python3 /tmp/lateral_tof.py $*'"
