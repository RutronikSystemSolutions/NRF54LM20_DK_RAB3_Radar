# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(nrf52840_bgt60)

target_sources(app PRIVATE src/main.c)

target_sources(app PRIVATE src/bgt60tr13c/xensiv_bgt60trxx_platform.c)
target_sources(app PRIVATE src/bgt60tr13c/xensiv_bgt60trxx.c)
target_sources(app PRIVATE src/bgt60tr13c/gpio_bgt60tr13c.c)

target_sources(app PRIVATE src/algo/presence_detection/src/doppler_fft.c)
target_sources(app PRIVATE src/algo/presence_detection/src/presence_detection.c)
target_sources(app PRIVATE src/algo/presence_detection/src/range_fft.c)
target_sources(app PRIVATE src/algo/presence_detection/src/location_filter.c)

target_sources(app PRIVATE src/algo/sensor_dsp/src/ifx_angle_dbf_f32.c)
target_sources(app PRIVATE src/algo/sensor_dsp/src/ifx_angle_monopulse_f32.c)
target_sources(app PRIVATE src/algo/sensor_dsp/src/ifx_arcsin_f32.c)
target_sources(app PRIVATE src/algo/sensor_dsp/src/ifx_cmplx_mean_removal_f32.c)
target_sources(app PRIVATE src/algo/sensor_dsp/src/ifx_doppler_cfft_f32.c)
target_sources(app PRIVATE src/algo/sensor_dsp/src/ifx_flip_f32.c)
target_sources(app PRIVATE src/algo/sensor_dsp/src/ifx_gen_steering_matrix_f32.c)
target_sources(app PRIVATE src/algo/sensor_dsp/src/ifx_mean_removal_f32.c)
target_sources(app PRIVATE src/algo/sensor_dsp/src/ifx_mti_f32.c)
target_sources(app PRIVATE src/algo/sensor_dsp/src/ifx_peak_search_f32.c)
target_sources(app PRIVATE src/algo/sensor_dsp/src/ifx_range_cfft_f32.c)
target_sources(app PRIVATE src/algo/sensor_dsp/src/ifx_range_fft_f32.c)
target_sources(app PRIVATE src/algo/sensor_dsp/src/ifx_rotate_f32.c)
target_sources(app PRIVATE src/algo/sensor_dsp/src/ifx_shift_cfft_f32.c)
target_sources(app PRIVATE src/algo/sensor_dsp/src/ifx_window_blackman_f32.c)
target_sources(app PRIVATE src/algo/sensor_dsp/src/ifx_window_blackmanharris_f32.c)
target_sources(app PRIVATE src/algo/sensor_dsp/src/ifx_window_hamming_f32.c)
target_sources(app PRIVATE src/algo/sensor_dsp/src/ifx_window_hann_f32.c)

target_include_directories(app PRIVATE src/algo/sensor_dsp/include)
target_include_directories(app PRIVATE src/algo/presence_detection/include)
