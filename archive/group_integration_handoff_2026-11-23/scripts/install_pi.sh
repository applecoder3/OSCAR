#!/usr/bin/env bash
# Compatibility wrapper for the previous script name.
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
exec bash "$ROOT/scripts/build_preflight.sh" "$@"
