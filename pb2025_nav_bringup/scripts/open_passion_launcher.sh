#!/usr/bin/env bash
set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd /home/nuc/rm_2026

source /opt/ros/humble/setup.bash
source /home/nuc/rm_2026/.local_apt/setup.bash
source /home/nuc/rm_2026/install/setup.bash

exec python3 "$SCRIPT_DIR/passion_launcher_ui.py"
