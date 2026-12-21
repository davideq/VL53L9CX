/**
 ******************************************************************************
 * @file    vl53l9_interface.h
 * @brief   Platform-agnostic device descriptor for the VL53L9 driver.
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2026 STMicroelectronics.
 * All rights reserved.
 *
 * This software is licensed under terms that can be found in the LICENSE file
 * in the root directory of this software component.
 * If no LICENSE file comes with this software, it is provided AS-IS.
 *
 ******************************************************************************
 */

#ifndef VL53L9_INTERFACE_H
#define VL53L9_INTERFACE_H

#include "vl53l9.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* when updating use semantic versioning (https://semver.org/) */
#define VL53L9_INTERFACE_MAJOR (1U)
#define VL53L9_INTERFACE_MINOR (0U)
#define VL53L9_INTERFACE_PATCH (0U)

/* Payload split applied by vl53l9_write(). The transport prepends a 2-byte
 * register address to each chunk, so no buffer larger than this is needed even
 * when uploading the ~10 KB firmware patch. Declared here so that the C
 * platform layer and the C++ transport can never disagree on the value. */
#ifndef VL53L9_PLATFORM_WRITE_CHUNK_SIZE
#define VL53L9_PLATFORM_WRITE_CHUNK_SIZE (256U)
#endif

#if (VL53L9_PLATFORM_WRITE_CHUNK_SIZE < 1U)
#error "VL53L9_PLATFORM_WRITE_CHUNK_SIZE must be >= 1"
#endif

/**
 * @brief Write @p size bytes to the 16-bit register @p reg.
 * @return 0 on success, non-zero otherwise.
 */
typedef int (*vl53l9_bus_write_t)(void *handle, uint16_t reg, const uint8_t *p_data, uint32_t size);

/**
 * @brief Read @p size bytes from the 16-bit register @p reg.
 * @return 0 on success, non-zero otherwise.
 */
typedef int (*vl53l9_bus_read_t)(void *handle, uint16_t reg, uint8_t *p_data, uint32_t size);

/**
 * @brief Block for @p delay_ms milliseconds.
 * @return 0 on success, non-zero otherwise.
 */
typedef int (*vl53l9_bus_wait_t)(void *handle, uint32_t delay_ms);

/**
 * @struct vl53l9_device_t
 * @brief Device descriptor passed as the opaque `p_dev` handle of the core driver.
 */
typedef struct {
  uint8_t address;      /**< 7-bit I3C dynamic address */
  vl53l9_vdda_t vdda;   /**< analog supply voltage the part is wired to */
  vl53l9_vddio_t vddio; /**< I/O supply voltage the part is wired to */
  uint32_t ext_clock;   /**< external clock frequency in Hz, 0 if internal */

  vl53l9_bus_write_t Write;
  vl53l9_bus_read_t Read;
  vl53l9_bus_wait_t Wait;
  void *handle; /**< opaque user context forwarded to the callbacks */
} vl53l9_device_t;

#ifdef __cplusplus
}
#endif

#endif /* VL53L9_INTERFACE_H */
