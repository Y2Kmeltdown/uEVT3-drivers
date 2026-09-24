#!/usr/bin/env bash
# loop.sh - one-command build + merge + flash for the dual-core CH32H417.
#
#   bash tools/loop.sh
#
# Uses the Mounriver Skill wrappers (GCC12 toolchain pinned via mounriver.toml)
# and flashes the merged image via wlink (x86 build, works with WCH's
# official driver).
#
# If the flash fails with "WCH-Link underlying protocol error: 0x55", the
# running firmware has locked the debug port. Recover with:
#   bash tools/recover-erase.sh     # then power-cycle the board ONCE

set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
# Per-machine settings (not tracked): copy tools/local.env.example to tools/local.env and edit it.
[ -f "$ROOT/tools/local.env" ] && . "$ROOT/tools/local.env"
: "${MOUNRIVER_SKILL_BIN:?set MOUNRIVER_SKILL_BIN (folder holding mounriver-build.sh / mounriver-flash.sh) in the environment or tools/local.env}"
SKILL_BIN="$MOUNRIVER_SKILL_BIN"

"$SKILL_BIN/mounriver-build.sh" "$ROOT/V3F"
"$SKILL_BIN/mounriver-build.sh" "$ROOT/V5F"
bash "$ROOT/tools/merge.sh"
"$SKILL_BIN/mounriver-flash.sh" "$ROOT/V3F"
