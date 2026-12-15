#!/bin/sh
# Starts the 3D scanner program. "./start.sh --demo" tries it without hardware.
cd "$(dirname "$0")" && exec "$HOME/scan3d-env/bin/python" app.py "$@"
