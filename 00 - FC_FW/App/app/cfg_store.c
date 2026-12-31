/**
 * @file  cfg_store.c
 * @brief Configuration image: parameters by id, load and save (see cfg_store.h).
 */
#include "cfg_store.h"
#include <string.h>

/* every parameter must have a slot, or cfg_params_put() drops the last ones without a word */
_Static_assert(PARAM_COUNT <= CFG_PARAM_SLOTS, "more parameters than image slots: raise CFG_PARAM_SLOTS (new version)");
_Static_assert(sizeof(cfg_image_t) == 1420u, "layout changed: raise CFG_VERSION, and convert the images of the version before");

void cfg_params_put(cfg_image_t *img, const float v[PARAM_COUNT])
{
    memset(img->params, 0, sizeof img->params);
    for (int i = 0; i < PARAM_COUNT; ++i) {
        img->params[i].id = g_param_def[i].id;
        img->params[i].value = v[i];
    }
}

void cfg_params_get(const cfg_image_t *img, float v[PARAM_COUNT])
{
    for (int i = 0; i < PARAM_COUNT; ++i) v[i] = g_param_def[i].def;
    for (unsigned k = 0; k < CFG_PARAM_SLOTS; ++k) {
        if (!img->params[k].id) continue;
        const int i = params_index(img->params[k].id);
        if (i >= 0) v[i] = img->params[k].value;
    }
}

int cfg_load(cfg_image_t *out)
{
    if (cfg_flash_read(CFG_VERSION, out, sizeof *out) != sizeof *out) return -1;
    return (out->magic == CFG_MAGIC && out->version == CFG_VERSION && out->size == sizeof *out) ? 0 : -1;
}

int cfg_save(cfg_image_t *img)
{
    img->magic = CFG_MAGIC; img->version = CFG_VERSION; img->size = sizeof *img;
    img->seq++;
    return cfg_flash_write(CFG_VERSION, img, sizeof *img);
}
