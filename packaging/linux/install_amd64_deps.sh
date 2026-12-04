#!/usr/bin/env bash
# The standalone app freezes icub_pybullet from the checkout. Install its
# dependencies with the CPU wheel, which provides the same open3d import.
set -euo pipefail
repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
"${1:?expected a build Python interpreter}" -m pip install \
  -r <(sed 's/^open3d\>/open3d-cpu/' "${repo_root}/icub_pybullet/requirements.txt") \
  -r "${repo_root}/studio/requirements.txt"
