#!/usr/bin/env python3
"""The number of a board in the signed images, as imgtool computes it from --vid acwing --cid h7-<board>:
  board_id.py <board>    16 bytes for C"""
import sys
import uuid

vendor = uuid.uuid5(uuid.NAMESPACE_DNS, "acwing")
print(",".join(f"0x{b:02x}" for b in uuid.uuid5(vendor, "h7-" + sys.argv[1]).bytes))
