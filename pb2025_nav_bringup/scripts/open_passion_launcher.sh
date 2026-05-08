#!/usr/bin/env bash
set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd /home/nuc/rm_2026
exec python3 "$SCRIPT_DIR/passion_launcher_ui.py"
