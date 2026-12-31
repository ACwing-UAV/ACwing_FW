# MCUboot: shared sources and keys

The bootloader of the STM32H743 is in [`04 - FC_H7_FW/boot`](../../04%20-%20FC_H7_FW/boot)
([how it works](../../03%20-%20Docs/firmware/h7.md#bootloader), [ADR 0021](../../03%20-%20Docs/decisions/0021-h7-bootloader.md)). This folder holds
what does not depend on the chip:

| Folder | Content |
|---|---|
| `port/` | `flash_map.c` (MCUboot flash-area API), `key_table.h` (the accepted keys), `mcuboot_config/`, `sysflash/` |
| `keys/` | the **development** key pair. Its private half is **not a secret**: it signs local and CI builds. `release_pubkeys.c`, the public halves of the two release keys, comes from `04 - FC_H7_FW/release/keys.py` ([ADR 0025](../../03%20-%20Docs/decisions/0025-release-keys.md)) |
| `third_party/mcuboot/` | the MCUboot sources used (bootutil, tinycrypt, the mbedtls ASN.1 parser), Apache-2.0, commit in `MCUBOOT_COMMIT` |
