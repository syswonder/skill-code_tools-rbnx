#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
set -euo pipefail
PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
cd "$PKG"

uv sync --frozen

# Executor imports the SDK from the configured checkout. The deployment supplies
# the primitive client modules on PYTHONPATH.
api="$(rbnx path robonix-api)"
site=$("$PKG/.venv/bin/python" -c 'import sysconfig; print(sysconfig.get_path("purelib"))')
printf '%s\n' "$api" >"$site/robonix.pth"
