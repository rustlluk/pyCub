#!/bin/sh
# Use the active Python environment with pyCub, Pillow and FFmpeg installed.
set -eu
cd "$(dirname "$0")"
exec "${PYTHON:-python}" record.py
