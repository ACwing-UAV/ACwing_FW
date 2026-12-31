#!/bin/sh
# Signed images for boot_test: three versions of random bytes with the development key, one with another key, one with the
# reserve key, one for the other board, one without a board. Random but always the same, so that a failure can be repeated. Sizes: 1, 2, 3 and 5 sectors.
set -e
OUT=build/boot_img
KEY="../../00 - FC_FW/Boot/keys/dev-ecdsa-p256.pem"
mkdir -p "$OUT"
raw() { python3 -c "import random,sys; sys.stdout.buffer.write(random.Random($1).randbytes($2))" > "$OUT/raw"; }
sign() { # key version name [board]
  imgtool sign -k "$1" --header-size 0x400 --pad-header --align 32 --max-align 32 --slot-size 0xC0000 --max-sectors 8 \
    ${4:+--vid acwing --cid "$4"} --version "$2" "$OUT/raw" "$OUT/$3.bin" >/dev/null; }
raw 1 200000; sign "$KEY" 0.1.0 v1 h7-fc_a
raw 2 90000;  sign "$KEY" 0.2.0 v2 h7-fc_a
raw 3 300000; sign "$KEY" 0.3.0 v3 h7-fc_a
raw 4 651264; sign "$KEY" 0.4.0 big h7-fc_a
raw 5 90000;  sign "$KEY" 0.5.0 nucleo h7-nucleo_h743; sign "$KEY" 0.6.0 noboard
imgtool keygen -k "$OUT/other.pem" -t ecdsa-p256; sign "$OUT/other.pem" 0.7.0 badkey h7-fc_a
# a second key, as in a release (ADR 0025): keys.c has both
imgtool keygen -k "$OUT/reserve.pem" -t ecdsa-p256; raw 6 90000; sign "$OUT/reserve.pem" 0.8.0 reserve h7-fc_a
python3 - "$OUT" <<'PY'
import sys
sys.path.insert(0, "../release")
import imgtool.keys, key_table
key_table.write(sys.argv[1] + "/keys.c", key_table.read(key_table.DEV_KEY)[0], imgtool.keys.load(sys.argv[1] + "/reserve.pem").get_public_bytes())
PY
