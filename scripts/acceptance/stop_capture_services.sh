#!/usr/bin/env bash
# Stop the services run_acceptance_capture.sh may have started (reverse order).
for s in localization sensors husky_base; do
    if systemctl is-active -q "$s"; then
        echo "stopping $s.service"
        sudo -n systemctl stop "$s.service"
    fi
done
