#!/bin/bash
# Gazebo / RViz の GUI をホストの X サーバに表示しつつコンテナを起動する。
set -e

IMAGE="ghcr.io/0xaaa8000/docker-unitree-ros2"
TARGET="sim"
TAG="surface11"
DEV_MODE=false
DOCKER_CMD=()

for arg in "$@"; do
    case "$arg" in
        --image=*)
            IMAGE="${arg#*=}"
            ;;
        --target=*)
            TARGET="${arg#*=}"
            ;;
        --tag=*)
            TAG="${arg#*=}"
            ;;
        --dev)
            DEV_MODE=true
            ;;
        *)
            DOCKER_CMD+=($arg)
            ;;
    esac
done

if [ "$DEV_MODE" = true ]; then
    HOST_SRC_PATH="$(pwd)/src/${TARGET}"
    if [ ! -d "$HOST_SRC_PATH" ]; then
        echo "error: mount target directory is not exist.: ${HOST_SRC_PATH}"
        exit 1
    fi

    HOST_COMMON_SRC_PATH="$(pwd)/src/common"
    if [ ! -d "$HOST_COMMON_SRC_PATH" ]; then
        echo "error: mount target directory is not exist.: ${HOST_COMMON_SRC_PATH}"
        exit 1
    fi

    CONTAINER_SRC_PATH="/ros2_ws/src"
    CONTAINER_COMMON_SRC_PATH="/opt/common_ws/src"
    MOUNT_OPTIONS=()
    MOUNT_OPTIONS+=(-v ${HOST_SRC_PATH}:${CONTAINER_SRC_PATH})
    MOUNT_OPTIONS+=(-v ${HOST_COMMON_SRC_PATH}:${CONTAINER_COMMON_SRC_PATH})

    echo "[ info ] Deb mode enabled. MOUNT_OPTIONS: ${MOUNT_OPTIONS[@]}"
fi

IMAGE="${IMAGE}/${TARGET}:${TAG}"

# コンテナからホストの X サーバへ接続できるようにする
xhost +local:root >/dev/null 2>&1 || true

DEVICE_ARGS=()
if [ -e /dev/ttyUSB0 ]; then
    DEVICE_ARGS+=(--device=/dev/ttyUSB0)
    echo "[ info ] USB LiDAR Enable"
fi
# Arduino (cmd_vel_converter が使う)。コンテナ起動時に挿さっているものだけ渡される
for dev in /dev/ttyACM*; do
    if [ -e "$dev" ]; then
        DEVICE_ARGS+=(--device=$dev)
        echo "[ info ] Arduino Enable: $dev"
    fi
done

# 機器の名前でポートを探す (robot_operation/serial_ports.py) ための /dev/serial/by-id
if [ -d /dev/serial ]; then
    DEVICE_ARGS+=(-v /dev/serial:/dev/serial:ro)
fi

GPU_ARGS=()
if docker info --format '{{json .Runtimes}}' 2>/dev/null | grep -q nvidia; then
    GPU_ARGS+=(--runtime=nvidia)
    GPU_ARGS+=(--gpus all)
    GPU_ARGS+=(-e NVIDIA_VISIBLE_DEVICES=all)
    GPU_ARGS+=(-e NVIDIA_DRIVER_CAPABILITIES=all)
    echo "[ info ] GPU(s) Enabled"
fi

DRI_ARGS=()
if [ -d "/dev/dri" ]; then
    DRI_ARGS+=(--device=/dev/dri:/dev/dri)
    echo "[ info ] Driver Mounted"
fi

# コンテナ内の /usr/lib/wsl は /opt/wsl-gpu/setup.sh が /usr/lib/wsl-host を元に組み立てる
WSL_ARGS=()
if [ -d "/usr/lib/wsl" ]; then
    WSL_ARGS+=(-v /usr/lib/wsl:/usr/lib/wsl-host:ro)
    echo "[ info ] WSL lib Mounted"
fi
if [ -e "/dev/dxg" ]; then
    WSL_ARGS+=(--device=/dev/dxg)
    echo "[ info ] WSL GPU device (/dev/dxg) Mounted"
fi

docker run -it --rm \
    "${GPU_ARGS[@]}" \
    --network host \
    --ipc host \
    "${DRI_ARGS[@]}" \
    -e DISPLAY=$DISPLAY \
    -e QT_X11_NO_MITSHM=1 \
    -e XDG_RUNTIME_DIR=/tmp/runtime-root \
    -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
    "${MOUNT_OPTIONS[@]}" \
    "${DEVICE_ARGS[@]}" \
    "${WSL_ARGS[@]}" \
    $IMAGE "${DOCKER_CMD[@]}"
