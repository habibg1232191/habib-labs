#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
if (( $# != 1 )) || [[ $1 != [5-8] ]]; then
    echo 'Укажите номер работы, например bash run.sh 8' >&2
    exit 2
fi
lab=$1
workspace="$PWD/.ros2_ws"
set +u
if [[ -z ${ROS_DISTRO:-} ]]; then
    setups=(/opt/ros/*/setup.bash)
    if [[ -r /opt/ros/humble/setup.bash ]]; then
        source /opt/ros/humble/setup.bash
    elif [[ ${#setups[@]} == 1 && -r ${setups[0]} ]]; then
        source "${setups[0]}"
    else
        echo 'Подключите ROS 2 в этом терминале через source /opt/ros/<версия>/setup.bash.' >&2
        exit 1
    fi
fi
if [[ ${ROS_VERSION:-} != 2 ]] || ! command -v ros2 >/dev/null; then
    echo 'В терминале требуется ROS 2.' >&2
    exit 1
fi
workspace="$workspace/$ROS_DISTRO"

build_lab() {
    local src="$PWD/robot-modeling-lab$1/src"
    local dir="$workspace/lab$1"
    shift
    mkdir -p "$dir"
    (
        cd "$dir"
        flock 8
        if [[ ! -f install/local_setup.bash || ! -f .built ||
              ( $dir == "$workspace/lab8" && "$workspace/lab7/.built" -nt .built ) ]] ||
            [[ -n $(find "$src" -type f -newer .built -print -quit) ]]; then
            if ! command -v colcon >/dev/null; then
                echo 'Для сборки пакетов ROS 2 нужен colcon.' >&2
                exit 1
            fi
            echo "Сборка ${dir##*/}..."
            colcon build --base-paths "$src" "$@"
            touch .built
        fi
    ) 8>"$dir/build.lock"
}

export ROS_DOMAIN_ID="3$1"
export QT_QPA_PLATFORM=xcb QT_X11_NO_MITSHM=1
if (( $1 <= 6 )); then
    build_lab "$lab"
    source "$workspace/lab$lab/install/local_setup.bash"
    if [[ $1 == 5 ]]; then
        exec ros2 launch --noninteractive turtle_manual_control lab5.launch.py
    fi
    exec ros2 launch turtle_auto_control lab6.launch.py
fi

if ! command -v gzserver >/dev/null || ! ros2 pkg prefix gazebo_ros >/dev/null 2>&1; then
    echo 'Для №7 и №8 нужны Gazebo Classic и пакет gazebo_ros. Целевая среда — ROS 2 Humble.' >&2
    exit 1
fi
if [[ -r /usr/share/gazebo/setup.sh ]]; then
    source /usr/share/gazebo/setup.sh
fi
linker=()
if command -v ld.lld >/dev/null; then
    linker=(-DCMAKE_EXE_LINKER_FLAGS=-fuse-ld=lld
            -DCMAKE_SHARED_LINKER_FLAGS=-fuse-ld=lld
            -DCMAKE_MODULE_LINKER_FLAGS=-fuse-ld=lld)
fi
build_lab 7 --merge-install --executor sequential --packages-up-to waterstridergazebo smtupool \
    --cmake-args -DCMAKE_CXX_STANDARD=17 -DBUILD_TESTING=OFF "${linker[@]}"
source "$workspace/lab7/install/local_setup.bash"
export GAZEBO_MASTER_URI="http://127.0.0.1:1134$1"
exec 9>>"$workspace/lab$1.lock"
flock -n 9 || { echo "Работа №$1 уже запущена." >&2; exit 1; }
if [[ $1 == 7 ]]; then
    exec bash robot-modeling-lab7/run_lab7.sh --native
fi
build_lab 8
source "$workspace/lab8/install/local_setup.bash"
export LAB8_RESULTS_DIR="$PWD/robot-modeling-lab8/results"
exec python3 -u -m waterstrider_pid_control.session supervise
