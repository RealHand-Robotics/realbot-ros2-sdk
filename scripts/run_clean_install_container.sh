#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
DEFAULT_ROS2_SDK_HOST_PATH="/home/realhand2/Documents/L30 Integration/ROS2-cloned/realbot-ros2-sdk"

ROS_DISTRO="${ROS_DISTRO:-}"
IMAGE="${IMAGE:-}"
CONTAINER_NAME="${CONTAINER_NAME:-}"
WORKSPACE_DIR="${WORKSPACE_DIR:-/workspaces/realhand_ros2_ws}"
LOCAL_SDK_HOST_PATH="${LOCAL_SDK_HOST_PATH:-}"
LOCAL_SDK_CONTAINER_PATH="${LOCAL_SDK_CONTAINER_PATH:-/host/realbot-python-sdk}"
ROS2_SDK_HOST_PATH="${ROS2_SDK_HOST_PATH:-${DEFAULT_ROS2_SDK_HOST_PATH}}"
L30_VENDOR_SDK_DIR="${L30_VENDOR_SDK_DIR:-}"
ENABLE_X11="${ENABLE_X11:-1}"
TZ="${TZ:-America/Los_Angeles}"

if [[ -z "${ROS_DISTRO}" ]]; then
    printf 'error: ROS_DISTRO must be set, for example humble or jazzy.\n' >&2
    exit 1
fi

if [[ -z "${IMAGE}" ]]; then
    case "${ROS_DISTRO}" in
        humble)
            IMAGE="ubuntu:22.04"
            ;;
        jazzy)
            IMAGE="ubuntu:24.04"
            ;;
        *)
            printf 'error: unsupported ROS_DISTRO %s. Set IMAGE explicitly.\n' "${ROS_DISTRO}" >&2
            exit 1
            ;;
    esac
fi

if [[ -z "${CONTAINER_NAME}" ]]; then
    CONTAINER_NAME="realhand-ros2-${ROS_DISTRO}-l30-clean-install"
fi

command -v docker >/dev/null 2>&1 || {
    printf 'error: docker is not installed or not on PATH.\n' >&2
    exit 1
}

[[ -d "${ROS2_SDK_HOST_PATH}" ]] || {
    printf 'error: ROS2_SDK_HOST_PATH does not exist: %s\n' "${ROS2_SDK_HOST_PATH}" >&2
    exit 1
}

if [[ -z "${L30_VENDOR_SDK_DIR}" && -n "${LOCAL_SDK_HOST_PATH}" ]]; then
    L30_VENDOR_SDK_DIR="${LOCAL_SDK_HOST_PATH}/src/realhand/vendor/l30/metal_canfd_analyzer"
fi

[[ -n "${L30_VENDOR_SDK_DIR}" ]] || {
    printf 'error: set L30_VENDOR_SDK_DIR or LOCAL_SDK_HOST_PATH.\n' >&2
    exit 1
}

[[ -r "${L30_VENDOR_SDK_DIR}/libcanbus(ubuntu22).tar" ]] || {
    printf 'error: missing L30 vendor library archive in %s\n' "${L30_VENDOR_SDK_DIR}" >&2
    exit 1
}

[[ -r "${L30_VENDOR_SDK_DIR}/99-canfd.rules" ]] || {
    printf 'error: missing L30 udev rule in %s\n' "${L30_VENDOR_SDK_DIR}" >&2
    exit 1
}

docker_args=(
    -it
    --name "${CONTAINER_NAME}"
    --hostname "${CONTAINER_NAME}"
    -e ROS_DISTRO="${ROS_DISTRO}"
    -e TZ="${TZ}"
    -e DEBIAN_FRONTEND=noninteractive
    -e WORKSPACE_DIR="${WORKSPACE_DIR}"
    -e LOCAL_SDK_CONTAINER_PATH="${LOCAL_SDK_CONTAINER_PATH}"
    -e L30_VENDOR_DIR=/vendor/l30
    --network host
    --device-cgroup-rule='c 189:* rmw'
    -v "${ROS2_SDK_HOST_PATH}":/host/realbot-ros2-sdk:ro
    -v "${L30_VENDOR_SDK_DIR}":/vendor/l30:ro
    -v /dev/bus/usb:/dev/bus/usb
)

if [[ -n "${LOCAL_SDK_HOST_PATH}" ]]; then
    if [[ ! -d "${LOCAL_SDK_HOST_PATH}" ]]; then
        printf 'error: LOCAL_SDK_HOST_PATH does not exist: %s\n' "${LOCAL_SDK_HOST_PATH}" >&2
        exit 1
    fi
    docker_args+=(-v "${LOCAL_SDK_HOST_PATH}:${LOCAL_SDK_CONTAINER_PATH}:ro")
fi

if [[ "${ENABLE_X11}" == "1" ]]; then
    [[ -n "${DISPLAY:-}" ]] || {
        printf 'error: DISPLAY is required when ENABLE_X11=1. Set ENABLE_X11=0 for headless tests.\n' >&2
        exit 1
    }
    [[ -S /tmp/.X11-unix/X0 ]] || {
        printf 'error: /tmp/.X11-unix/X0 is unavailable. Set ENABLE_X11=0 for headless tests.\n' >&2
        exit 1
    }
    command -v xhost >/dev/null 2>&1 || {
        printf 'error: xhost is required when ENABLE_X11=1. Set ENABLE_X11=0 for headless tests.\n' >&2
        exit 1
    }
    xhost +si:localuser:root >/dev/null
    docker_args+=(
        -e DISPLAY="${DISPLAY}"
        -e QT_X11_NO_MITSHM=1
        -v /tmp/.X11-unix:/tmp/.X11-unix:rw
    )
fi

docker rm -f "${CONTAINER_NAME}" >/dev/null 2>&1 || true

exec docker run \
    "${docker_args[@]}" \
    "${IMAGE}" \
    bash -lc 'cat <<"EOF"
Clean L30 ROS 2 test container.

The mounted ROS 2 checkout is /host/realbot-ros2-sdk.
The L30 vendor files are in /vendor/l30. Before testing L30 hardware:
  tar -xvf "/vendor/l30/libcanbus(ubuntu22).tar" -C /usr/local/lib/
  ldconfig

Run the repository installation instructions yourself, for example:
  cd /host/realbot-ros2-sdk
  bash ./install.sh --workspace /workspaces/realhand_ros2_ws

The host udev rule must already be installed; do not install it inside this container.
EOF
cd /host/realbot-ros2-sdk && exec bash'
