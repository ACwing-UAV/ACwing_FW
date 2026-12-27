/**
 * @file  flow_load.h
 * @brief Loads the firmware of the flow board (STM32C011) through the ROM bootloader of ST, on the same Qwiic bus (ADR 0022).
 *
 * The flight controller carries the image that goes with its own firmware. A bridge with another version is sent to its ROM
 * bootloader (flow_enter_rom); a bridge without firmware, or cut half way by a power loss, starts there by itself. Either way it
 * answers at FLOW_ROM_ADDR_7BIT, and it is loaded.
 *
 * One bus transaction for each flow_load_step(): the other devices of the bus keep being read. Protocol of AN4221, with the
 * commands that do not hold the clock line.
 *
 * The first 8 bytes of the image are written last: until then the chip counts as empty and starts the ROM bootloader at power-on.
 * Every block is read back. No RTOS and no hardware: host-tested (Tests/host/test_flow_load.c).
 */
#ifndef FLOW_LOAD_H
#define FLOW_LOAD_H

#include <stdint.h>
#include "flow_bridge.h"

#define FLOW_ROM_ADDR_7BIT   0x64u
#define FLOW_CHIP_ID         0x0443u     /**< STM32C011: anything else at this address is left alone */
#define FLOW_FLASH_ADDR      0x08000000u
#define FLOW_PAGES           8u          /**< of 2 KB */
#define FLOW_IMAGE_MAX       (FLOW_PAGES * 2048u)
#define FLOW_LOAD_TRIES      3u          /**< loads, until the next start of the flight controller */
#define FLOW_LOAD_ASKS       2u          /**< requests to enter the bootloader, the same */

/** From the start of the image: "ACWF", major, minor, patch, 0 */
#define FLOW_IMAGE_ID        0xC0u

typedef struct { const uint8_t *data; uint32_t len; } flow_image_t;

typedef enum {
    FLOW_LOAD_NONE = 0,         /**< nothing to do, or no image in this firmware */
    FLOW_LOAD_ASKED,            /**< the bridge was sent to its bootloader. When it stays so: it did not go there */
    FLOW_LOAD_RUNNING,
    FLOW_LOAD_DONE,             /**< loaded and started */
    FLOW_LOAD_FAILED            /**< FLOW_LOAD_TRIES used up, or another chip at that address */
} flow_load_state_t;

/** rom: write (first byte of the frame as register number) and recv. An image without a good identity counts as none */
void    flow_load_init(const sensor_bus_t *rom, const flow_image_t *img);
/** 1 = this bridge must get the image: another version, it can enter its bootloader, requests left */
uint8_t flow_load_wants(const flow_t *f);
/** sends the bridge to its bootloader */
void    flow_load_ask(flow_t *f);
/** the bootloader answers: 1 = the loading starts now */
uint8_t flow_load_start(void);
uint8_t flow_load_busy(void);
/** one transaction, every 5 ms or slower */
void    flow_load_step(uint32_t now_ms);
flow_load_state_t flow_load_state(void);
uint8_t flow_load_percent(void);

#endif /* FLOW_LOAD_H */
