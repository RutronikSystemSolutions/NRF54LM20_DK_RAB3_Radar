/******************************************************************************
* File Name:   hal_gpio_bgt60tr13c.h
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
#ifndef HAL_GPIO_BGT60TR13C_H_
#define HAL_GPIO_BGT60TR13C_H_
#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

/**
 * @brief IRQ callback function type
 * 
 * @param param Callback parameter
 */
typedef void (*irq_cb_t)(void* param);

/**
 * @brief hal_gpio_bgt60tr13c_init
 * 
 * @return true Success
 * @return false Failed
 */
bool hal_gpio_bgt60tr13c_init(irq_cb_t cb);

/**
 * @brief Set RST pin output state.
 * @param state 0 low, ~0 high
 */
void hal_gpio_bgt60tr13c_rst_pin_set_state(uint32_t state);

/**
 * @brief Set NSS(SPI_CS) pin output state.
 * @param state 0 low, ~0 high
 */
void hal_gpio_bgt60tr13c_nss_pin_set_state(uint32_t state);

/**
 * @brief Set LDO enable (SEN_PWR) pin output state.
 * @param state 0 low, ~0 high
 */
void hal_gpio_bgt60tr13c_sen_pwr_pin_set_state(uint32_t state);

#ifdef __cplusplus
}
#endif
#endif   // HAL_GPIO_BGT60TR13C_H_
/* ---------------------------------------------------------------------------
 * end of file
 * --------------------------------------------------------------------------*/