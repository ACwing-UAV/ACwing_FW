/**
 * A signed firmware file (*.signed.bin, MCUboot format): what the app must know before sending it. The drone checks hash,
 * signature and board again by itself. Port of parse_image() in `02 - Tools/01 - Python/acwing_tools/fwupdate.py`.
 */
import { hex } from "../protocol/messages";
import { FwError } from "./client";

export interface FwImage {
  data: Uint8Array;
  version: string;
  /** start of the SHA-256 and of the board number, hex: the same values as in the FW frame */
  id: string;
  board: string;
}

const TLV = { SHA256: 0x10, BOARD: 0x75, INFO: 0x6907, PROTECTED: 0x6908 } as const;

export function parseImage(file: Uint8Array): FwImage {
  const dv = new DataView(file.buffer, file.byteOffset, file.byteLength);
  if (file.length < 32 || dv.getUint32(0, true) !== 0x96f3b83d) throw new FwError("notFirmware");
  const u16 = (at: number) => dv.getUint16(at, true);
  const tlv = new Map<number, Uint8Array>();
  let end = u16(8) + dv.getUint32(12, true);
  for (const magic of u16(10) ? [TLV.PROTECTED, TLV.INFO] : [TLV.INFO]) {
    if (end + 4 > file.length || u16(end) !== magic) throw new FwError("damaged");
    let at = end + 4;
    end += u16(end + 2);
    if (end > file.length) throw new FwError("damaged");
    while (at + 4 <= end) {
      const n = u16(at + 2);
      tlv.set(u16(at), file.subarray(at + 4, at + 4 + n));
      at += 4 + n;
    }
  }
  const sha = tlv.get(TLV.SHA256);
  if (sha?.length !== 32) throw new FwError("damaged");
  return {
    data: file.slice(0, end), version: `${file[20]}.${file[21]}.${u16(22)}`,
    id: hex(sha.subarray(0, 8)), board: hex((tlv.get(TLV.BOARD) ?? new Uint8Array()).subarray(0, 4)),
  };
}
