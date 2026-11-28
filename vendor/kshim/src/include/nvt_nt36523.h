/* SPDX-License-Identifier: MIT */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <touch.h>
#include <Library/cr_resources.h>

typedef struct kshim_nvt_touch {
    uintptr_t miso_base;
    uintptr_t mosi_base;
    uintptr_t sclk_base;
    uintptr_t cs_gpio_addr;
    uintptr_t irq_gpio_addr;
    kshim_touch_t *touch;
    void (*delay_us)(void *context, uint32_t us);
    void *delay_context;
    uint32_t last_clk_cfg;
    uint32_t last_irq_stat;
    uint8_t last_pt0;
    bool active;
    bool initialized;
} kshim_nvt_touch_t;

int kshim_nvt_init(kshim_nvt_touch_t *nvt, kshim_touch_t *touch,
                   const struct CrQupResources *qup,
                   uintptr_t scratch_addr, uint32_t scratch_size,
                   void (*delay_us)(void *, uint32_t), void *delay_ctx);
int kshim_nvt_poll(kshim_nvt_touch_t *nvt);
void kshim_nvt_quiesce(kshim_nvt_touch_t *nvt);
