#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
export LABUTOPIA_REPO="${LABUTOPIA_REPO:-/root/LabUtopia}"
export PYTHONPATH="$PWD:${LABUTOPIA_DEPS:-/root/work/verify_gpu/deps}:${PYTHONPATH:-}"
exec env -u HTTP_PROXY -u HTTPS_PROXY -u ALL_PROXY -u http_proxy -u https_proxy -u all_proxy \
  "${ISAAC_SIM_PYTHON:-/root/isaacsim/python.sh}" -m tasks.pour_liquid.run "$@"
