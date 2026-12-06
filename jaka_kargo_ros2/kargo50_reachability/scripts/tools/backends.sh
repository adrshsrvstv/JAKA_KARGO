#!/bin/bash
# Start or stop MoveIt collision-check backends (move_group from demo.launch.py, no RViz), one per ROS domain.
#   backends.sh start 120-123 140-143     # ranges or single domains; waits until each is ready
#   backends.sh stop                      # stops every backend started here (whole process groups)
# Logs and process-group ids go to $KARGO_BACKENDS_DIR (default /tmp/kargo50_backends).
set -u
DIR=${KARGO_BACKENDS_DIR:-/tmp/kargo50_backends}
WS=$(cd "$(dirname "$(readlink -f "$0")")/../../.." && pwd)     # the colcon workspace (jaka_kargo_ros2)
case "${1:-}" in
  stop)
    for g in $(cat "$DIR/pgids" 2>/dev/null); do kill -9 -- "-$g" 2>/dev/null; done
    rm -f "$DIR/pgids"; echo "stopped"; exit 0 ;;
  start) shift ;;
  *) sed -n '2,5p' "$0"; exit 1 ;;
esac
domains=()
for a in "$@"; do
  if [[ $a == *-* ]]; then domains+=($(seq "${a%-*}" "${a#*-}")); else domains+=("$a"); fi
done
mkdir -p "$DIR"
set +u                                   # the ROS setup scripts read unset variables
source /opt/ros/jazzy/setup.bash
source "$WS/install/setup.bash"
set -u
for d in "${domains[@]}"; do
  ROS_DOMAIN_ID=$d setsid ros2 launch jaka_kargo_moveit_config demo.launch.py use_rviz_sim:=true use_rviz:=false \
    > "$DIR/$d.log" 2>&1 &
  echo $! >> "$DIR/pgids"
done
ready=0
for d in "${domains[@]}"; do
  for _ in $(seq 180); do grep -q "You can start planning" "$DIR/$d.log" && break; sleep 1; done
  if grep -q "You can start planning" "$DIR/$d.log"; then ready=$((ready + 1)); else echo "domain $d NOT READY (see $DIR/$d.log)"; fi
done
echo "ready: $ready of ${#domains[@]}"
