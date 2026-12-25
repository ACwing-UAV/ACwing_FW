#!/usr/bin/env python3
"""Checks on the linked image, for errors that neither the compiler nor the linker reports:

  - the interrupts in use have their own handler in the vector table (a wrong name leaves the empty default one);
  - the functions of the ST stack that app/bridge.c wraps are still called through the wrapper (CubeMX may generate the
    files again): without them the time of arrival and the sign of life of the BLE thread are lost;
  - the buffers shared with the radio core are in the shared RAM.
"""
import argparse, struct, subprocess, sys

HANDLERS = {11: "SVC_Handler", 14: "PendSV_Handler", 15: "SysTick_Handler", 3: "HardFault_Handler",
            16 + 3: "RTC_WKUP_IRQHandler", 16 + 11: "DMA1_Channel1_IRQHandler", 16 + 12: "DMA1_Channel2_IRQHandler",
            16 + 26: "TIM1_TRG_COM_TIM17_IRQHandler", 16 + 36: "USART1_IRQHandler", 16 + 44: "IPCC_C1_RX_IRQHandler",
            16 + 45: "IPCC_C1_TX_IRQHandler", 16 + 46: "HSEM_IRQHandler"}
WRAPS = ["hci_notify_asynch_evt", "hci_user_evt_proc", "SVCCTL_UserEvtRx"]
SHARED = ["BleCmdBuffer", "EvtPool", "SystemCmdBuffer"]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("elf")
    ap.add_argument("--prefix", default="arm-none-eabi-")
    a = ap.parse_args()
    run = lambda *c: subprocess.run(c, check=True, capture_output=True).stdout
    sym = {}
    for line in run(a.prefix + "nm", a.elf).decode().splitlines():
        f = line.split()
        if len(f) == 3:
            sym[f[2]] = int(f[0], 16)
    image = a.elf.removesuffix(".elf") + ".vectors"
    run(a.prefix + "objcopy", "-O", "binary", "-j", ".isr_vector", a.elf, image)
    with open(image, "rb") as f:
        data = f.read()
    vec = struct.unpack(f"<{len(data) // 4}I", data)
    err = []
    for i, name in HANDLERS.items():
        if name not in sym or vec[i] & ~1 != sym[name] & ~1 or vec[i] & ~1 == sym["Default_Handler"] & ~1:
            err.append(f"vector {i}: not {name}")
    asm = run(a.prefix + "objdump", "-d", "--no-show-raw-insn", a.elf).decode()
    for w in WRAPS:
        if not any(f"<__wrap_{w}>" in x and "\tb" in x for x in asm.splitlines()):
            err.append(f"nobody calls {w} through its wrapper")
    for s in SHARED:
        if not 0x20030000 <= sym.get(s, 0) < 0x20032800:
            err.append(f"{s} is not in the shared RAM")
    for e in err:
        print("FAIL", e)
    print(f"image: {len(HANDLERS)} handlers, {len(WRAPS)} wrappers, {len(SHARED)} shared buffers, {len(err)} errors")
    return 1 if err else 0


if __name__ == "__main__":
    sys.exit(main())
