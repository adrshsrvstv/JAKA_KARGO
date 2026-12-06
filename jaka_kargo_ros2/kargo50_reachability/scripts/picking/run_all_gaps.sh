#!/bin/bash
# Study B, as run for the results in rack_qr_lab_mock/picking: four gaps in parallel, two search passes, then merge,
# figure and viewer. About 40 min on a 32-core machine with 32 move_group backends.
# Needs: the built workspace, and a Python with Pinocchio (ROS Jazzy) + pin-pink + qpsolvers[daqp] (requirements.txt)
# as $PY. The STEP conversion needs gmsh ($PY_GMSH, default $PY).
set -eu
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
ROOT=$(cd "$HERE/../.." && pwd)                       # kargo50_reachability/
WS=$(cd "$ROOT/.." && pwd)                            # jaka_kargo_ros2/
RUNS=${RUNS:-$ROOT/rack_qr_lab_mock/picking/runs}
STEP=${STEP:-$WS/Rack_QR_lab_mock.STEP}
PY=${PY:-python3}; PY_GMSH=${PY_GMSH:-$PY}
GAPS=(0.02 0.10 0.20 0.30)
set +u; source /opt/ros/jazzy/setup.bash; source "$WS/install/setup.bash"; set -u   # ROS setup reads unset vars
mkdir -p "$RUNS/logs"

# 1) the rack at each gap (base front edge -> rack face)
for g in "${GAPS[@]}"; do
  [ -f "$RUNS/gap_$g/obstacle.stl" ] || "$PY_GMSH" "$HERE/../step_to_obstacle.py" "$STEP" --out "$RUNS/gap_$g" --gap "$g"
done

# 2) 32 backends: per gap 4 with the rack as boxes (120+) and 4 with the exact mesh (140+)
"$HERE/../tools/backends.sh" start 120-135 140-155
trap '"$HERE/../tools/backends.sh" stop' EXIT

# 3) two passes, all gaps in parallel; pass 2 uses new random starts and more sideways positions
for pass in "L1 12 11" "L2 16 12"; do
  set -- $pass; name=$1 options=$2 offset=$3
  i=0; pids=()
  for g in "${GAPS[@]}"; do
    "$PY" "$HERE/oriented_gap.py" "$RUNS/gap_$g" --box-domains $((120 + 4*i))-$((123 + 4*i)) \
      --mesh-domains $((140 + 4*i))-$((143 + 4*i)) --ik-procs 8 --seeds 24 --options "$options" \
      --seed-offset "$offset" --level --sub "$name" > "$RUNS/logs/gap_${g}_$name.log" 2>&1 &
    pids+=($!); i=$((i + 1))
  done
  for p in "${pids[@]}"; do wait "$p"; done
done

# 4) merge passes, figure, viewer (20 cm shown first)
for g in "${GAPS[@]}"; do "$PY" "$HERE/merge_passes.py" "$RUNS/gap_$g" L1 L2; done
"$PY" "$HERE/plot_oriented.py" --runs "$RUNS"
"$PY" "$HERE/oriented_viewer.py" --runs "$RUNS" --default 2
