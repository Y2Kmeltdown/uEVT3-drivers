#!/usr/bin/env bash
# Merge V3F + V5F images into one flashable binary, mimicking the IDE's Merge.Bin:
#   V3F image at 0x00000000, pad with 0xFF up to 0x00010000, V5F image appended.
# Boundary must match V3F/Ld/Link_v3f.ld's FLASH LENGTH (stock 64K - this
# project needs neither Ethernet nor a big mailbox, unlike HOST_SS_ACCESS_
# SECTOR, so it stays at the template default) and V5F/Ld/Link_v5f.ld's
# FLASH ORIGIN (also stock, 0x00010000) - see either file's own comment.
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
V3F_BIN="$ROOT/V3F/obj/HOST_SS_EVT3_DECODE_V3F.bin"
V5F_BIN="$ROOT/V5F/obj/HOST_SS_EVT3_DECODE_V5F.bin"
OUT="$ROOT/tools/Merge.Bin"

python - "$V3F_BIN" "$V5F_BIN" "$OUT" <<'EOF'
import sys
v3_path, v5_path, out_path = sys.argv[1:4]
v3 = open(v3_path, 'rb').read()
v5 = open(v5_path, 'rb').read()
BOUNDARY = 0x10000
if len(v3) > BOUNDARY:
    raise SystemExit(f"V3F image too large for {BOUNDARY:#x} slot: {len(v3)} bytes")
img = v3 + b'\xff' * (BOUNDARY - len(v3)) + v5
open(out_path, 'wb').write(img)
print(f"Merge.Bin: {len(img)} bytes (V3F {len(v3)} + pad {BOUNDARY - len(v3)} + V5F {len(v5)})")
EOF
