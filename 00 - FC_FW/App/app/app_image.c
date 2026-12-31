/**
 * @file  app_image.c
 * @brief The saved configuration in flash, loaded at the start (see app_int.h).
 */
#include "app_int.h"
#include "fc_core.h"
#include "fc_shared.h"
#include "params.h"
#include <string.h>

/* Every change of the flash image is made on a copy (s_next) and becomes the
 * image in RAM (app.img) only once it is in flash: a failed write leaves RAM as it
 * was (calibration backups, done mask, name). app.img.params always holds the
 * parameters last SAVED: only PARAM_SAVE puts the RAM values in; CAL_SAVE,
 * CAL_RESTORE, SET_NAME and the battery record keep them, so unsaved edits are
 * not written behind the user's back and stay flagged "not saved". */
static cfg_image_t s_next;

cfg_image_t *app_image_begin(void) { s_next = app.img; return &s_next; }

/* a firmware update writes the same flash bank */
uint8_t app_fw_busy(void) { return (uint8_t)(app.cfg.fw && app.cfg.fw->busy()); }

int app_image_commit(void)
{
    if (app_fw_busy()) return -1;
    if (fc_flash_begin() != 0) return -1;                 /* armed since the command was checked */
    const int rc = cfg_save(&s_next);
    fc_flash_end();
    if (rc != 0) return -1;
    app.img = s_next;
    return 0;
}

static void image_defaults(const float mag_hi_default[3])
{
    memset(&app.img, 0, sizeof app.img);
    cal_set_defaults(&app.img.cal, mag_hi_default);
    cal_set_defaults(&app.img.bak, mag_hi_default);
    memcpy(app.img.name, "ACwing #1", 9);
    app.img.batt_used_scale_i = 1.0f;
}

const cal_set_t *app_task_boot(const float mag_hi_default[3])
{
    params_defaults();
    /* straight into app.img: the image (~1.4 KB) is not put on the boot stack, which the interrupts use later */
    if (cfg_load(&app.img) == 0) {
        float v[PARAM_COUNT];
        cfg_params_get(&app.img, v);
        params_load(v, PARAM_COUNT);
        app.img.name[15] = '\0';
    } else {
        image_defaults(mag_hi_default);
    }
    params_mark_saved();
    app.cal = app.img.cal;
    fsh_reset();
    /* the ImuTask takes these before starting the estimator */
    (void)fsh_apply_post(PV2_CAL_GYRO, &app.cal);
    (void)fsh_apply_post(PV2_CAL_ACCEL, &app.cal);
    (void)fsh_apply_post(PV2_CAL_COMPASS, &app.cal);
    (void)fsh_apply_post(PV2_CAL_LEVEL, &app.cal);
    app_sticks_apply(&app.cal.sticks);              /* invalid (never calibrated) = the default scale */
    return &app.cal;
}
