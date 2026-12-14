/******************************************************************************
* File Name:   gpio_bgt60tr13c.c
*
*  Company: Rutronik Elektronische Bauelemente GmbH
*
* Rutronik Elektronische Bauelemente GmbH Disclaimer: The evaluation board
* including the software is for testing purposes only and,
* because it has limited functions and limited resilience, is not suitable
* for permanent use under real conditions. If the evaluation board is
* nevertheless used under real conditions, this is done at one’s responsibility;
* any liability of Rutronik is insofar excluded
*******************************************************************************/

#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>

#include "hal_gpio_bgt60tr13c.h"

static const struct gpio_dt_spec ChipSelect =
    GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), bgt_cs_gpios);

static const struct gpio_dt_spec LdoEn =
    GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), bgt_sen_pwr_gpios);

static const struct gpio_dt_spec ModPwr =
    GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), bgt_mod_pwr_gpios);

static const struct gpio_dt_spec Rst =
    GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), bgt_mod_rst_gpios);

static const struct gpio_dt_spec SenRst =
    GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), bgt_sen_rst_gpios);

static const struct gpio_dt_spec Irq =
    GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), bgt_irq_gpios);

static struct gpio_callback IrqCb = {0};

static void (*IrqEvtCb)(void *param) = NULL;
static void *IrqEvtParam = NULL;

static void irq_handler(const struct device *dev, struct gpio_callback *cb,
                        uint32_t pin) {
    if (NULL != IrqEvtCb) {
        IrqEvtCb(IrqEvtParam);
    }
}

bool hal_gpio_bgt60tr13c_init(irq_cb_t cb) {
    if (NULL != cb) {
        IrqEvtCb = cb;
    } else {
        return (false);
    }

    if (gpio_is_ready_dt(&ChipSelect)) {
        if (0 != gpio_pin_configure_dt(&ChipSelect, GPIO_OUTPUT_ACTIVE)) {
            return (false);
        }
    }

    if (gpio_is_ready_dt(&LdoEn)) {
        if (0 != gpio_pin_configure_dt(&LdoEn, GPIO_OUTPUT_ACTIVE)) {
            return (false);
        }
    }

    if (gpio_is_ready_dt(&ModPwr)) {
        if (0 != gpio_pin_configure_dt(&ModPwr, GPIO_OUTPUT_ACTIVE)) {
            return (false);
        }
    }

    if (gpio_is_ready_dt(&Rst)) {
        if (0 != gpio_pin_configure_dt(&Rst, GPIO_OUTPUT_ACTIVE)) {
            return (false);
        }
    }

    if (gpio_is_ready_dt(&SenRst)) {
        if (0 != gpio_pin_configure_dt(&SenRst, GPIO_OUTPUT_ACTIVE)) {
            return (false);
        }
    }    

    if (gpio_is_ready_dt(&Irq)) {
        if (0 != gpio_pin_configure_dt(&Irq, GPIO_INPUT | GPIO_PULL_DOWN)) {
            return (false);
        }
        gpio_pin_interrupt_configure_dt(&Irq, GPIO_INT_EDGE_RISING);
        gpio_init_callback(&IrqCb, irq_handler, BIT(Irq.pin));
        gpio_add_callback(Irq.port, &IrqCb);
    }

    return true;
}

void hal_gpio_bgt60tr13c_rst_pin_set_state(uint32_t state) {
    gpio_pin_set_dt(&Rst, (0 == state) ? 0 : 1);
}

void hal_gpio_bgt60tr13c_nss_pin_set_state(uint32_t state) {
    gpio_pin_set_dt(&ChipSelect, (0 == state) ? 0 : 1);
}

void hal_gpio_bgt60tr13c_sen_pwr_pin_set_state(uint32_t state) {
    gpio_pin_set_dt(&LdoEn, (0 == state) ? 0 : 1);
}