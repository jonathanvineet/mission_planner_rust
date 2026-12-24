#!/usr/bin/env bash
# Shared helpers for the packaging scripts (sourced, not executed).
set -euo pipefail

PKG_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$PKG_DIR/.." && pwd)"
APP_NAME="Mission Planner RS"
BIN_NAME="missionplanner-rs"
CRATE="missionplanner"
BUNDLE_ID="io.github.jonathanvineet.MissionPlannerRS"
APP_ID="io.github.jonathanvineet.MissionPlannerRS"
DIST="${DIST:-$ROOT/dist}"
TARGET_DIR="${CARGO_TARGET_DIR:-$ROOT/target}"

# VERSION: from the environment (CI passes the tag without the leading v), else from the
# workspace Cargo.toml.
if [[ -z "${VERSION:-}" ]]; then
    VERSION="$(sed -n '/^\[workspace.package\]/,/^\[/{s/^version *= *"\(.*\)"/\1/p;}' "$ROOT/Cargo.toml" | head -n1)"
fi
VERSION="${VERSION#v}"
# Numeric x.y.z part (Windows/Apple version fields do not accept suffixes like -rc1).
VERSION_NUM="$(echo "$VERSION" | sed -E 's/^([0-9]+(\.[0-9]+){0,2}).*/\1/')"
export VERSION VERSION_NUM

mkdir -p "$DIST"

log() { printf '\033[1;32m==>\033[0m %s\n' "$*"; }
