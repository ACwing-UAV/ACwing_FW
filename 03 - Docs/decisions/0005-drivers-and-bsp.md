# 0005. Portable `drivers/` separate from board-specific `bsp/`

- **Status:** Accepted
- **Date:** 2026-10-27 (renamed from `platform/` to `bsp/` the same day)

## Context

The same firmware runs on more than one board, with the sensors on different
buses. A single "drivers" folder was proposed.

## Decision

Two folders, with a clear boundary:

| Folder | Content | Depends on |
|---|---|---|
| `App/drivers/` | chip drivers: LSM6DSV16X, VL53L1X, flow bridge | only the `sensor_bus_t` / `vl53_bus_t` function pointers |
| `bsp/` | board support: buses with DMA, serial ports, flash, USB, clocks. Today in `04 - FC_H7_FW/bsp`; only the USB descriptors are in `App/bsp` | registers of the chip, FreeRTOS |

Task logic that used to sit in the binding moved to `app/`. For example, the
ExtTask probing and polling is now `app/ext_sens.c`, and its binding is
`app/qwiic.c` of the board.

## Consequences

- Everything in `drivers/` builds in the host tests. Nothing in `bsp/` does,
  and that is visible from the folder alone.
- A new board changes `bsp/`, not the drivers.
- Cost: one more folder, and a binding function per bus.

## Alternatives considered

- **One flat `drivers/` folder.** Simpler to browse, but it hides which code
  can be tested without the board.
- **`drivers/chips` + `drivers/stm32`.** The same boundary under one folder.
  It was judged equivalent, and `bsp` is the usual embedded name for the
  second part.
