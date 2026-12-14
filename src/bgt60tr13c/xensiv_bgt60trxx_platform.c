/******************************************************************************
* File Name:   xensiv_bgt60trxx_platform.c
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
#include "xensiv_bgt60trxx_platform.h"

#include "hal_gpio_bgt60tr13c.h"

#include <zephyr/kernel.h>

#include <zephyr/drivers/spi.h>

void xensiv_bgt60trxx_platform_rst_set(const void* iface, bool val) {
    (void)iface;
    hal_gpio_bgt60tr13c_rst_pin_set_state(val ? 1 : 0);
}

void xensiv_bgt60trxx_platform_sensor_power_set(const void* iface, bool val) {
    (void)iface;
    hal_gpio_bgt60tr13c_sen_pwr_pin_set_state(val ? 1 : 0);
}

void xensiv_bgt60trxx_platform_spi_cs_set(const void* iface, bool val) {
    (void)iface;
    hal_gpio_bgt60tr13c_nss_pin_set_state(val ? 1 : 0);
}

int32_t xensiv_bgt60trxx_platform_spi_transfer(void* iface,
                                               uint8_t* tx_data,
                                               uint8_t* rx_data,
                                               uint32_t len) {
    /*spi_iface_config_t* spi = (spi_iface_config_t*)iface;
    spi->iface->lock();
    spi->iface->transfer(spi->spi_handle, tx_data, rx_data, len);
    spi->iface->unlock();*/

    struct spi_dt_spec* spi_spec = (struct spi_dt_spec*) iface;

    struct spi_buf tx_buf[1] = {{
        .buf = tx_data,
        .len = len,
    }};

    struct spi_buf_set tx = {
        .buffers = tx_buf,
        .count = 1,
    };

    struct spi_buf rx_buf[1] = {{
        .buf = rx_data,
        .len = len,
    }};

    struct spi_buf_set rx = {
        .buffers = rx_buf,
        .count = 1,
    };

    spi_transceive_dt(spi_spec, &tx, &rx);
    
    return 0;
}

int32_t xensiv_bgt60trxx_platform_spi_fifo_read(void* iface,
                                                uint16_t* rx_data,
                                                uint32_t len) {
    /*spi_iface_config_t* spi = (spi_iface_config_t*)iface;
    spi->iface->lock();
    uint32_t data_len = (len * 12) / 8;
    spi->iface->read(spi->spi_handle, (uint8_t*)rx_data, data_len);
    spi->iface->unlock();*/
    
    uint32_t data_len = (len * 12) / 8;

    struct spi_buf rx_buf[1] = {{
        .buf = (uint8_t*)rx_data,
        .len = data_len,
    }};
    struct spi_buf_set rx = {
        .buffers = rx_buf,
        .count = 1,
    };

    struct spi_dt_spec* spi_spec = (struct spi_dt_spec*) iface;

    spi_transceive_dt(spi_spec, NULL, &rx);
    return 0;
}

void xensiv_bgt60trxx_platform_delay(uint32_t ms) {
    k_msleep(ms);
}

uint32_t xensiv_bgt60trxx_platform_word_reverse(uint32_t x) {
    return (((x & 0x000000ffUL) << 24) | ((x & 0x0000ff00UL) << 8) |
            ((x & 0x00ff0000UL) >> 8) | ((x & 0xff000000UL) >> 24));
}

void xensiv_bgt60trxx_platform_assert(bool expr) {
    if (!expr) {
        return;
    }
}