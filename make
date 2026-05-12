#!/usr/bin/env bash
set -Eeuo pipefail

targets=$(cd src && for d in */; do printf -- '%s ' "${d%/}"; done)
cmake --build build --target $targets App_CycCore "$@"
