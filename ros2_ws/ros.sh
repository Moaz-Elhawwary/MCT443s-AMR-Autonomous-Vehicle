#!/usr/bin/env bash
# Start the ROS 2 container if needed, then open a shell in it.
# Usage:
#   ./ros.sh                 -> shell in the container
#   ./ros.sh --build         -> rebuild the image first (after Dockerfile changes)
#   ./ros.sh ros2 topic list -> run one command in the container
set -e

CONTAINER=amr_ros2
cd "$(dirname "$(readlink -f "$0")")"     # the folder holding docker-compose.yml

if [[ "$1" == "--build" ]]; then
    shift
    echo "Rebuilding image..."
    docker compose up -d --build
elif [[ "$(docker inspect -f '{{.State.Running}}' "$CONTAINER" 2>/dev/null)" != "true" ]]; then
    echo "Starting $CONTAINER..."
    docker compose up -d
    # wait until it is actually running
    for _ in $(seq 1 20); do
        [[ "$(docker inspect -f '{{.State.Running}}' "$CONTAINER" 2>/dev/null)" == "true" ]] && break
        sleep 0.5
    done
fi

if [[ $# -gt 0 ]]; then
    # one-off command, with ROS + workspace sourced
    docker exec -it "$CONTAINER" bash -ic "$*"
else
    docker exec -it "$CONTAINER" bash
fi