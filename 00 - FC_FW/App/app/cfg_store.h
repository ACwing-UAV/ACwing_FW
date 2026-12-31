/**
 * @file  cfg_store.h
 * @brief Persistent configuration: parameters, drone name, calibrations and
 *        one backup per calibration type (HANDOVER_FW.md §8, §10).
 *
 * Every save writes the whole image as one record, with the version of the
 * image as its id. The journal of the board (ADR 0017) appends it, checks it
 * with a CRC and reads it back: a reset or a power loss during a save leaves
 * the previous image valid. Without a valid image the defaults are used.
 *
 * The version as id: a firmware update that raises it and is taken back by the
 * bootloader still finds the images of its own version.
 *
 * The flash access is a small backend (cfg_flash_*), implemented for the
 * STM32H743 in 04 - FC_H7_FW/app/cfg_flash.c and in RAM by the host test.
 */
#ifndef CFG_STORE_H
#define CFG_STORE_H

#include <stdint.h>
#include "params.h"
#include "calib_mgr.h"

#define CFG_MAGIC        0x43574341u    /**< "ACWC" */
#define CFG_VERSION      5u             /**< versions 1 to 4 never ran on this hardware: not read */
#define CFG_PARAM_SLOTS  128u           /**< room for parameters added later  */

/** one parameter: stored by id, so the table can grow without a migration */
typedef struct {
    uint16_t id;                     /**< 0 = empty slot                           */
    uint16_t rsv;
    float    value;
} cfg_param_t;

typedef struct {
    uint32_t    magic;
    uint16_t    version;
    uint16_t    size;
    uint32_t    seq;                 /**< saves since the first one                */
    cfg_param_t params[CFG_PARAM_SLOTS];
    char        name[16];
    cal_set_t   cal;                 /**< saved calibrations                       */
    cal_set_t   bak;                 /**< previous set, per type (CAL_RESTORE)     */
    uint32_t    bak_mask;            /**< bit (type-1): bak holds a set for it      */
    float       batt_used_mah;       /**< charge used in the last flight            */
    float       batt_used_scale_i;   /**< current scale it was counted with         */
    uint8_t     reserved[72];        /**< zero; for later fields                    */
    uint32_t    rsv;                 /**< zero (the journal has the CRC)            */
} cfg_image_t;

/** parameters <-> slots (unknown ids ignored, missing ids -> default) */
void cfg_params_put(cfg_image_t *img, const float values[PARAM_COUNT]);
void cfg_params_get(const cfg_image_t *img, float values[PARAM_COUNT]);

/* ---- backend ---- */
uint32_t cfg_flash_read(uint8_t id, void *dst, uint32_t cap);          /**< newest record with this id; its length, 0 = none */
int      cfg_flash_write(uint8_t id, const void *data, uint32_t len);  /**< 0 = written and read back */

/* ---- store ---- */
/** newest valid image; 0 = found, -1 = none (out is then meaningless) */
int  cfg_load(cfg_image_t *out);
/** saves img (header filled here); 0 = ok */
int  cfg_save(cfg_image_t *img);

#endif /* CFG_STORE_H */
