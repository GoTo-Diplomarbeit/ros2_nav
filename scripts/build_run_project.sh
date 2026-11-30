#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."

HOTSPOT=false
case "$#" in
    0) ;;
    1)
        case "$1" in
            --hotspot) HOTSPOT=true ;;
            --no-hotspot) HOTSPOT=false ;;
            --help|-h)
                echo "Usage: $0 [--hotspot|--no-hotspot]"
                exit 0
                ;;
            *)
                echo "Usage: $0 [--hotspot|--no-hotspot]" >&2
                exit 2
                ;;
        esac
        ;;
    *)
        echo "Usage: $0 [--hotspot|--no-hotspot]" >&2
        exit 2
        ;;
esac

# Override with SERVICE=release-nvidia for GPU rendering (see README)
SERVICE=${SERVICE:-release}

docker compose up -d --remove-orphans "$SERVICE"
docker compose exec "$SERVICE" bash -c '
    set -e
    cd /ws
    source /opt/ros/jazzy/setup.bash
    source /unitree_go2_sim/install/setup.bash
    colcon build --symlink-install --packages-select goto
    source install/setup.bash
    exec ros2 launch goto bringup.launch.py log_level:=warn "hotspot:=$1"
' _ "$HOTSPOT"
