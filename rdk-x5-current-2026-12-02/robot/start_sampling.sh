#!/usr/bin/env bash
set -eu
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
sudo -v
for i in 3 2 1; do
    echo "$i"
    sleep 1
done
exec sudo python3 -B collect_while_driving.py "$@"
