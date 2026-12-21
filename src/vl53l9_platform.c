/**
 ******************************************************************************
 * @file    vl53l9_platform.c
 * @brief   Register-level bindings of the VL53L9 driver.
 *
 * Arduino port: this file is bus-agnostic. Every access is forwarded to the
 * callbacks stored in the device descriptor, which are installed by the
 * VL53L9Sensor class. Multi-byte register values are little-endian on the wire,
 * while the 16-bit register address itself is sent big-endian by the transport.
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

#include "vl53l9_platform.h"
#include "vl53l9_interface.h"
#include <stddef.h>
#include <string.h>

static vl53l9_device_t *_dev_of(void *const p_dev)
{
  return (vl53l9_device_t *)p_dev;
}

int vl53l9_read(void *const p_dev, uint16_t address, uint8_t *p_values, uint32_t size)
{

  vl53l9_device_t *p_device = _dev_of(p_dev);

  if ((p_device == NULL) || (p_device->Read == NULL) || (p_values == NULL) || (size == 0U)) {
    return VL53L9_ERROR_PLATFORM;
  }

  if (p_device->Read(p_device->handle, address, p_values, size) != 0) {
    return VL53L9_ERROR_PLATFORM;
  }

  return VL53L9_ERROR_NONE;
}

int vl53l9_read_async(void *const p_dev, uint16_t address, volatile uint8_t *p_values, uint32_t size)
{

  /* The asynchronous DMA path is not implemented in the Arduino port. The
   * blocking vl53l9_get_frame() path covers the same functionality. */
  (void)p_dev;
  (void)address;
  (void)p_values;
  (void)size;

  return VL53L9_ERROR_PLATFORM;
}

int vl53l9_read8(void *const p_dev, uint16_t address, uint8_t *p_value)
{

  int ret;
  uint8_t data_read[1];

  if (p_value == NULL) {
    return VL53L9_ERROR_PLATFORM;
  }

  ret = vl53l9_read(p_dev, address, data_read, 1U);
  if (ret != VL53L9_ERROR_NONE) {
    return ret;
  }

  *p_value = data_read[0];

  return VL53L9_ERROR_NONE;
}

int vl53l9_read16(void *const p_dev, uint16_t address, uint16_t *p_value)
{

  int ret;
  uint8_t data_read[2];

  if (p_value == NULL) {
    return VL53L9_ERROR_PLATFORM;
  }

  ret = vl53l9_read(p_dev, address, data_read, 2U);
  if (ret != VL53L9_ERROR_NONE) {
    return ret;
  }

  *p_value = (uint16_t)(((uint16_t)data_read[0] << 0) | ((uint16_t)data_read[1] << 8));

  return VL53L9_ERROR_NONE;
}

int vl53l9_read32(void *const p_dev, uint16_t address, uint32_t *p_value)
{

  int ret;
  uint8_t data_read[4];

  if (p_value == NULL) {
    return VL53L9_ERROR_PLATFORM;
  }

  ret = vl53l9_read(p_dev, address, data_read, 4U);
  if (ret != VL53L9_ERROR_NONE) {
    return ret;
  }

  *p_value = ((uint32_t)data_read[0] << 0) | ((uint32_t)data_read[1] << 8) | ((uint32_t)data_read[2] << 16) |
             ((uint32_t)data_read[3] << 24);

  return VL53L9_ERROR_NONE;
}

int vl53l9_write(void *const p_dev, uint16_t address, uint8_t *p_values, uint32_t size)
{

  vl53l9_device_t *p_device = _dev_of(p_dev);
  uint32_t offset = 0U;

  if ((p_device == NULL) || (p_device->Write == NULL) || (p_values == NULL) || (size == 0U)) {
    return VL53L9_ERROR_PLATFORM;
  }

  while (offset < size) {
    const uint32_t remaining = size - offset;
    const uint32_t chunk =
      (remaining < VL53L9_PLATFORM_WRITE_CHUNK_SIZE) ? remaining : (uint32_t)VL53L9_PLATFORM_WRITE_CHUNK_SIZE;
    const uint32_t addr32 = (uint32_t)address + offset;

    if (addr32 > 0xFFFFU) {
      return VL53L9_ERROR_PLATFORM;
    }

    if (p_device->Write(p_device->handle, (uint16_t)addr32, &p_values[offset], chunk) != 0) {
      return VL53L9_ERROR_PLATFORM;
    }

    offset += chunk;
  }

  return VL53L9_ERROR_NONE;
}

int vl53l9_write8(void *const p_dev, uint16_t address, uint8_t value)
{

  uint8_t data_write[1];

  data_write[0] = value;

  return vl53l9_write(p_dev, address, data_write, 1U);
}

int vl53l9_write16(void *const p_dev, uint16_t address, uint16_t value)
{

  uint8_t data_write[2];

  data_write[0] = (uint8_t)((value >> 0) & 0xFFU);
  data_write[1] = (uint8_t)((value >> 8) & 0xFFU);

  return vl53l9_write(p_dev, address, data_write, 2U);
}

int vl53l9_write32(void *const p_dev, uint16_t address, uint32_t value)
{

  uint8_t data_write[4];

  data_write[0] = (uint8_t)((value >> 0) & 0xFFU);
  data_write[1] = (uint8_t)((value >> 8) & 0xFFU);
  data_write[2] = (uint8_t)((value >> 16) & 0xFFU);
  data_write[3] = (uint8_t)((value >> 24) & 0xFFU);

  return vl53l9_write(p_dev, address, data_write, 4U);
}

int vl53l9_wait_ms(void *const p_dev, uint32_t delay_ms)
{

  vl53l9_device_t *p_device = _dev_of(p_dev);

  if ((p_device == NULL) || (p_device->Wait == NULL)) {
    return VL53L9_ERROR_PLATFORM;
  }

  if (p_device->Wait(p_device->handle, delay_ms) != 0) {
    return VL53L9_ERROR_PLATFORM;
  }

  return VL53L9_ERROR_NONE;
}

int vl53l9_get_config_vddio(void *const p_dev, vl53l9_vddio_t *voltage)
{

  vl53l9_device_t *p_device = _dev_of(p_dev);

  if ((p_device == NULL) || (voltage == NULL)) {
    return VL53L9_ERROR_PLATFORM;
  }

  *voltage = p_device->vddio;

  return VL53L9_ERROR_NONE;
}

int vl53l9_get_config_vdda(void *const p_dev, vl53l9_vdda_t *voltage)
{

  vl53l9_device_t *p_device = _dev_of(p_dev);

  if ((p_device == NULL) || (voltage == NULL)) {
    return VL53L9_ERROR_PLATFORM;
  }

  *voltage = p_device->vdda;

  return VL53L9_ERROR_NONE;
}

int vl53l9_get_config_ext_clock(void *const p_dev, uint32_t *ext_clock)
{

  vl53l9_device_t *p_device = _dev_of(p_dev);

  if ((p_device == NULL) || (ext_clock == NULL)) {
    return VL53L9_ERROR_PLATFORM;
  }

  *ext_clock = p_device->ext_clock;

  return VL53L9_ERROR_NONE;
}
