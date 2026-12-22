#!/usr/bin/env bash
set -eo pipefail

source /opt/ros/jazzy/setup.bash
source /workspace/install/setup.bash
export ROS_LOG_DIR=/tmp/store-ros-logs
export PYTHONUNBUFFERED=1

output=${DEMO_OUTPUT:-/artifacts}
mkdir -p "$output"
live=false
caption='Müşteri soruları test sürücüsünden ROS 2 olayı olarak gönderilir.'
if [[ ${1:-} == --live ]]; then
    live=true
    caption='Windows mikrofonu ve yerel Türkçe konuşma tanıma açık.'
    if [[ ${DEMO_INPUT:-} == replay ]]; then
        caption='Yerel konuşma tanıma, önceden hazırlanmış WAV ile sınanıyor.'
    fi
fi
if [[ ${1:-} == --headless ]]; then
    ros2 launch store_robot store.launch.py >"$output/gazebo-headless.log" 2>&1 &
    simulation=$!
    trap 'kill -TERM "$simulation" 2>/dev/null || true; wait "$simulation" || true' EXIT
    python3 scripts/demo_scenario.py | tee "$output/headless-test.txt"
    exit
fi

export DISPLAY=:97
export LIBGL_ALWAYS_SOFTWARE=1
export XDG_RUNTIME_DIR=/tmp/store-runtime
mkdir -m 700 -p "$XDG_RUNTIME_DIR"
export PULSE_SERVER="unix:$XDG_RUNTIME_DIR/pulse/native"
pulseaudio --daemonize=yes --exit-idle-time=-1 --log-target=stderr
pactl load-module module-null-sink sink_name=store_demo >/dev/null
pactl set-default-sink store_demo

processes=()
cleanup() {
    for pid in "${processes[@]}"; do
        kill -TERM "$pid" 2>/dev/null || true
    done
    pulseaudio --kill || true
}
trap cleanup EXIT

Xvfb "$DISPLAY" -screen 0 1280x900x24 -nolisten tcp >"$output/display.log" 2>&1 &
processes+=("$!")
sleep 1
openbox >"$output/window-manager.log" 2>&1 &
processes+=("$!")
ros2 launch store_robot store.launch.py mode:=-v1 >"$output/gazebo-gui.log" 2>&1 &
processes+=("$!")
if ! $live; then
    python3 scripts/speech.py >"$output/speech.log" 2>&1 &
    processes+=("$!")
fi

for attempt in {1..45}; do
    if wmctrl -r 'Gazebo' -e 0,0,0,1278,628; then break; fi
    sleep 1
done

: >"$output/scenario.txt"
xterm -title 'ROS 2 Gosterim Kaydi' -fa 'DejaVu Sans Mono' -fs 11 -bg '#15212e' -fg '#e7edf5' \
    -geometry '115x12+0-0' -hold -e bash -c '
    printf "  C++ BehaviorTree.CPP  |  mission.xml\n"
    sed -n "4,14p" /workspace/install/share/store_robot/config/mission.xml
    sleep 6
    clear
    printf "\n  ROS 2  |  C++ BehaviorTree.CPP  |  Vize Prototipi\n\n"
    printf "  %s\n\n" "$2"
    tail -n +1 -s 0.15 -f "$1" | sed -u "/^{/d"
' _ "$output/scenario.txt" "$caption" &
processes+=("$!")
sleep 1
wmctrl -r 'ROS 2 Gosterim Kaydi' -e 0,0,658,1278,215

ffmpeg -hide_banner -loglevel warning -y \
    -thread_queue_size 128 -f x11grab -framerate 20 -video_size 1280x900 -i "$DISPLAY" \
    -thread_queue_size 128 -f pulse -i store_demo.monitor \
    -c:v libx264 -preset ultrafast -crf 18 -pix_fmt yuv420p -c:a aac -b:a 128k \
    -movflags +faststart "$output/vize-prototipi.tmp.mp4" >"$output/recording.log" 2>&1 &
recorder=$!
sleep 4
set +e
if $live; then
    python3 scripts/live_bridge.py "$output/scenario.txt"
    result=$?
else
    python3 scripts/demo_scenario.py 2>&1 | tee "$output/scenario.txt"
    result=$?
fi
set -e
sleep 2
kill -INT "$recorder" 2>/dev/null || true
wait "$recorder" || true
if [[ $result != 0 ]]; then
    mv -f "$output/vize-prototipi.tmp.mp4" "$output/failed-demo.mp4"
    exit "$result"
fi
mv -f "$output/vize-prototipi.tmp.mp4" "$output/vize-prototipi.mp4"
