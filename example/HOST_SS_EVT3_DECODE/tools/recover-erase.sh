#!/usr/bin/env bash
# recover-erase.sh - one-command recovery for a debug-locked CH32H417.
#
# Replicates WCH-LinkE Utility's "clear all code flash by power off":
# sends the probe firmware a power-off-erase command; the probe power-cycles
# the target, catches it at boot before firmware can re-lock the debug port,
# and mass-erases the code flash. No physical intervention needed.
#
# Use when flashing fails with "WCH-Link underlying protocol error: 0x55"
# (running firmware disabled SWJ / drives the SWD-shared PB8/PB9 pins).
# NRST-based erase does NOT work on this board (RST line not wired).
#
# Root-cause avoidance: firmware that keeps SWJ open (no GPIO_Remap_SWJ_Disable,
# no USBHS host on PB8/PB9) never needs this.

set -euo pipefail
# Uses `wlink` from PATH, or the one named by WLINK (environment or tools/local.env). On Windows use the
# 32-bit (x86) wlink build: it works with WCH's official WCH-Link driver, the x86_64 build needs a
# WinUSB/Zadig driver swap.
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
[ -f "$ROOT/tools/local.env" ] && . "$ROOT/tools/local.env"
WLINK="${WLINK:-wlink}"
exec "$WLINK" erase --method power-off --chip CH32H41X
