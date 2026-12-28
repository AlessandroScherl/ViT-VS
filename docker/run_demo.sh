#!/bin/bash
# Headless ViT-VS simulation trials (Table I of the paper), then the comparison with the paper.
#   N            number of starting poses per condition (default 4), taken from the fixed order in poses.txt;
#                the comparison with Table I is made for 48
#   INDICES      explicit comma-separated pose numbers (0..499) instead of N
#   CONDITIONS   default "dino:standard dino:perturbed"; methods dino, dino_norot, sift, orb, akaze
#   VITVS_OUT    results folder (default: a new temporary folder)
#   STEP         control period in lock-step with the simulation, s (default 0.1 = the 10 Hz of the paper's Fig. 4 for
#                308 px); 0 runs Gazebo in real time with the unmodified upstream loop
#   RENDER       gpu (VirtualGL on EGL, default) or cpu (Mesa software rendering)
#   DEADLINE_S   start no new trial after this many seconds (default: no limit)
set -u
HERE=$(cd "$(dirname "$0")" && pwd)
WS=/opt/catkin_ws
# the ROS setup files use unset variables
set +u; source $WS/devel/setup.bash; set -u
export PYTHONPATH=$WS/src/ibvs/src:$WS/src/gazebo_vel_broadcaster/src:$PYTHONPATH ROS_LOG_DIR=${ROS_LOG_DIR:-$(mktemp -d)}
# one thread per library: more threads than allowed CPUs made a control step five times slower
export OMP_NUM_THREADS=${OMP_NUM_THREADS:-1} OPENBLAS_NUM_THREADS=${OPENBLAS_NUM_THREADS:-1}
OUT=${VITVS_OUT:-$(mktemp -d)}
WORK=$(mktemp -d)
CONFIG=$WS/src/ibvs/config/config.yaml
CONDITIONS=${CONDITIONS:-"dino:standard dino:perturbed"}
INDICES=${INDICES:-$(head -n "${N:-4}" "$HERE/poses.txt" | paste -sd,)}
DEADLINE=0
[ -n "${DEADLINE_S:-}" ] && DEADLINE=$(($(date +%s) + DEADLINE_S))
PREFIX=""
STEP=${STEP:-0.1}
[ "${RENDER:-gpu}" = gpu ] && PREFIX="/opt/VirtualGL/bin/vglrun -d egl"

Xvfb :77 -screen 0 1280x1024x24 +extension GLX -nolisten tcp > "$WORK/xvfb.log" 2>&1 &
XVFB=$!
LOCKSTEP=true SENSORS=lean
[ "$STEP" = 0 ] && LOCKSTEP=false SENSORS=""
LAUNCH=""
cleanup() {
    [ -n "$LAUNCH" ] && kill -INT "$LAUNCH" 2> /dev/null && wait "$LAUNCH" 2> /dev/null
    kill "$XVFB" 2> /dev/null
}
trap cleanup EXIT
export DISPLAY=:77

MODELS=$WS/src/ibvs/models
case "$CONDITIONS" in *perturbed*)
    # model i+1 belongs to pose i, as in the published main()
    python3 "$HERE/make_perturbed.py" $WS/src/ibvs "$WORK/perturbed" \
        $(tr , '\n' <<< "$INDICES" | awk '{print $1 + 1}') > "$WORK/perturbed.log" 2>&1 || cat "$WORK/perturbed.log"
    MODELS=$MODELS:$WORK/perturbed/models ;;
esac

for condition in $CONDITIONS; do
    method=${condition%%:*} image=${condition##*:}
    name=${method}_${image}
    mkdir -p "$OUT/$name"
    echo "[demo] $name, poses $INDICES"
    roslaunch "$HERE/vitvs_headless.launch" gl_prefix:="$PREFIX" models:="$MODELS" lockstep:="$LOCKSTEP" sensors:="$SENSORS" \
        > "$OUT/$name/launch.log" 2>&1 &
    LAUNCH=$!
    timeout 60 bash -c 'until rosservice list 2> /dev/null | grep -q /gazebo/spawn_sdf_model; do sleep 1; done'
    sleep 5
    extra=()
    [ "$STEP" != 0 ] && extra+=(--step "$STEP" --fast)
    [ "$image" = perturbed ] && extra+=(--perturbed "$WORK/perturbed/models")
    python3 "$HERE/run_trials.py" --method "$method" --indices "$INDICES" --out "$OUT/$name" --config "$CONFIG" \
        --deadline "$DEADLINE" "${extra[@]}" > "$OUT/$name/controller.log" 2>&1
    grep '^\[trial' "$OUT/$name/controller.log" || tail -n 20 "$OUT/$name/controller.log"
    kill -INT "$LAUNCH" 2> /dev/null; wait "$LAUNCH" 2> /dev/null; LAUNCH=""
done

python3 "$HERE/evaluate.py" "$OUT"
