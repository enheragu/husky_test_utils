#!/usr/bin/env bash
# Run the tests of this folder in a network-isolated Ubuntu 20.04 container
# (the robot's OS), where the power-off path is tested too. Nothing in the
# container reaches the network or the host's services.
#
#   test/run_docker.sh [unittest targets, e.g. test_safe_shutdown.TestSafeShutdown.test_dry_run_changes_nothing]
#
# Env: IMAGE (default ros:noetic-perception, Ubuntu 20.04 with python3; the
# tests themselves use no ROS).
set -eu
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
REPO=$(cd "$HERE/.." && pwd)
IMAGE=${IMAGE:-ros:noetic-perception}

exec docker run --rm --network none -v "$REPO:/repo:ro" -w /repo/test -e PYTHONDONTWRITEBYTECODE=1 "$IMAGE" \
    python3 -m unittest -v "$@"
