/**
 ******************************************************************************
 * @file    VL53L9Sensor.h
 * @brief   Arduino class for the VL53L9 ToF 3D LiDAR sensor (I3C or I2C).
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

#ifndef __VL53L9SENSOR_H__
#define __VL53L9SENSOR_H__

#if defined(STM32_CORE_VERSION) && (STM32_CORE_VERSION <= 0x020C0000)
  #error "This library is not compatible with the core version used. Please update the core."
#endif

#include "Arduino.h"
#include "Wire.h"
#include <string.h>

/* I3C is optional: boards without an I3C controller can still use I2C. */
#if (defined(I3C1_BASE) || defined(I3C2_BASE)) && !defined(I3C_SUPPORTED)
  #define I3C_SUPPORTED
  #include "I3C.h"
#endif

#include "vl53l9.h"
#include "vl53l9_interface.h"
#include "vl53l9_utils.h"

/** 7-bit I3C static address. */
#define VL53L9_I3C_STATIC_ADDRESS ((uint8_t)VL53L9_DEFAULT_7BIT_ADDRESS)

/** 7-bit I2C address (same value as the I3C static address). */
#define VL53L9_I2C_ADDRESS VL53L9_I3C_STATIC_ADDRESS

/** Size of the Wire buffer; a write transfer carries 2 address bytes plus payload.
 *  Transfers are split in chunks that are multiples of 4 bytes, so that every
 *  burst starts on a 32-bit register boundary. */
#ifndef VL53L9_I2C_BUFFER_LEN
  #define VL53L9_I2C_BUFFER_LEN (255U)
#endif

#if (VL53L9_I2C_BUFFER_LEN < 6U) || (VL53L9_I2C_BUFFER_LEN > 255U)
  #error "VL53L9_I2C_BUFFER_LEN must be in the range 6..255"
#endif

/** Timeout applied to every blocking I3C transfer, in milliseconds. */
#ifndef VL53L9_I3C_TIMEOUT_MS
  #define VL53L9_I3C_TIMEOUT_MS (1000U)
#endif

/** Settling time around an XSHUT pulse, in milliseconds. */
#ifndef VL53L9_XSHUT_DELAY_MS
  #define VL53L9_XSHUT_DELAY_MS (50U)
#endif

#if defined(I3C_SUPPORTED)
/** Transfer mode used on the I3C bus. */
typedef enum {
  I3C_PROPERTY_NONE = 0,       /**< I3C private transfers at the dynamic address */
  I3C_PROPERTY_I2C_LEGACY = 1  /**< legacy I2C transfers at the static address */
} vl53l9cx_i3c_bus_property_t;
#endif

extern "C" {
  int VL53L9_io_read(void *handle, uint16_t reg, uint8_t *p_data, uint32_t size);
  int VL53L9_io_write(void *handle, uint16_t reg, const uint8_t *p_data, uint32_t size);
  int VL53L9_io_wait(void *handle, uint32_t delay_ms);
}

class VL53L9Sensor {
  public:
#if defined(I3C_SUPPORTED)
    VL53L9Sensor(I3CBus *i3c,
                 int xshut_pin = -1,
                 int sync_in_pin = -1,
                 vl53l9_vdda_t vdda = VDDA_2V8,
                 vl53l9_vddio_t vddio = VDDIO_1V8,
                 uint32_t ext_clock = 12000000U);
#endif
    VL53L9Sensor(TwoWire *i2c,
                 int xshut_pin = -1,
                 int sync_in_pin = -1,
                 vl53l9_vdda_t vdda = VDDA_2V8,
                 vl53l9_vddio_t vddio = VDDIO_1V8,
                 uint32_t ext_clock = 12000000U);
    VL53L9Sensor(const VL53L9Sensor &) = delete;
    VL53L9Sensor &operator=(const VL53L9Sensor &) = delete;
    int begin();
    int init();
    int end();
    void on();
    void off();
    void reset();
    int setSyncIn(uint8_t level);
    int getSyncIn(uint8_t *p_level);
#if defined(I3C_SUPPORTED)
    uint8_t getStaticAddress() const;
    uint8_t getDynAddress() const;
    int setDynAddress(uint8_t dyn_address);
    int setI3CBusProperty(vl53l9cx_i3c_bus_property_t property);
    vl53l9cx_i3c_bus_property_t getI3CBusProperty() const;
#endif
    int getDeviceId(uint32_t *p_id);
    int getCalibData(uint8_t *p_buffer);
    int getStatus(vl53l9_status_t *p_status);
    int getComConfig(uint8_t *p_address_7bit, uint8_t *p_instance_id);
    int setComConfig(uint8_t address_7bit, uint8_t instance_id);
    int getHwConfig(vl53l9_hw_config_t *p_config);
    int setHwConfig(vl53l9_hw_config_t config);
    int getPowerMode(vl53l9_power_mode_t *p_mode);
    int setPowerMode(vl53l9_power_mode_t mode);
    int getSyncMode(vl53l9_sync_mode_t *p_mode);
    int setSyncMode(vl53l9_sync_mode_t mode);
    int getFramePeriod(uint32_t *p_frame_period_us);
    int setFramePeriod(uint32_t frame_period_us);
    int getContext(vl53l9_context_t *p_context);
    int setContext(vl53l9_context_t context);
    int getBinning(vl53l9_context_t context, uint8_t *p_binning);
    int setBinning(vl53l9_context_t context, uint8_t binning);
    int getExposure(vl53l9_context_t context, uint16_t *p_exposure_ms);
    int setExposure(vl53l9_context_t context, uint16_t exposure_ms);
    int getDss(vl53l9_context_t context, vl53l9_dss_mode_t *p_mode);
    int setDss(vl53l9_context_t context, vl53l9_dss_mode_t mode);
    int getDssDefaultIndex(uint8_t *p_index);
    int setDssDefaultIndex(uint8_t index);
    int setProfile(vl53l9_profile_t *p_profile);
    int start();
    int stop();
    int triggerFrame();
    int pollFrame(uint8_t *p_is_ready);
    int getFrame(uint8_t *p_buffer, uint16_t size);
    static int getRawBufferSize(uint8_t binning, vl53l9_dss_mode_t dss_mode, uint16_t *p_size);
    static int getResolution(uint8_t binning, uint8_t *p_width, uint8_t *p_height);
    static int parseFrame(uint8_t *p_buffer, size_t size, vl53l9_frame_t *p_frame);
  private:
    friend int VL53L9_io_read(void *handle, uint16_t reg, uint8_t *p_data, uint32_t size);
    friend int VL53L9_io_write(void *handle, uint16_t reg, const uint8_t *p_data, uint32_t size);
    friend int VL53L9_io_wait(void *handle, uint32_t delay_ms);
    int IO_Read(uint16_t reg, uint8_t *p_data, uint32_t size)
    {
      if ((p_data == nullptr) || (size == 0U)) {
        return VL53L9_ERROR_PLATFORM;
      }
      if (dev_i2c != nullptr) {
        const uint32_t max_chunk = VL53L9_I2C_BUFFER_LEN & ~3U;
        uint32_t offset = 0U;
        while (offset < size) {
          const uint32_t chunk = ((size - offset) > max_chunk) ? max_chunk : (size - offset);
          const uint16_t addr = (uint16_t)(reg + offset);
          dev_i2c->beginTransmission(address);
          dev_i2c->write((uint8_t)((addr >> 8) & 0xFFU));
          dev_i2c->write((uint8_t)(addr & 0xFFU));
          if (dev_i2c->endTransmission(false) != 0) {
            return VL53L9_ERROR_PLATFORM;
          }
          if (dev_i2c->requestFrom(address, (uint8_t)chunk) != chunk) {
            return VL53L9_ERROR_PLATFORM;
          }
          for (uint32_t i = 0U; i < chunk; i++) {
            if (!dev_i2c->available()) {
              return VL53L9_ERROR_PLATFORM;
            }
            p_data[offset + i] = (uint8_t)dev_i2c->read();
          }
          offset += chunk;
        }
        return VL53L9_ERROR_NONE;
      }
#if defined(I3C_SUPPORTED)
      if (dev_i3c != nullptr) {
        uint8_t reg_buf[2];
        reg_buf[0] = (uint8_t)((reg >> 8) & 0xFFU);
        reg_buf[1] = (uint8_t)(reg & 0xFFU);
        if (bus_property == I3C_PROPERTY_NONE) {
          if ((dev_i3c->write(address, reg_buf, 2U, VL53L9_I3C_TIMEOUT_MS) != 0) ||
              (dev_i3c->read(address, p_data, size, VL53L9_I3C_TIMEOUT_MS) != 0)) {
            dev_i3c->flushAllFifos();
            return VL53L9_ERROR_PLATFORM;
          }
        } else if (bus_property == I3C_PROPERTY_I2C_LEGACY) {
          /* Legacy I2C transfer at the static address, before the dynamic address assignment. */
          if (dev_i3c->i2cWriteRead(i3c_static7, reg_buf, 2U, p_data, size, VL53L9_I3C_TIMEOUT_MS) != 0) {
            dev_i3c->flushAllFifos();
            return VL53L9_ERROR_PLATFORM;
          }
        } else {
          return VL53L9_ERROR_PLATFORM;
        }
        return VL53L9_ERROR_NONE;
      }
#endif
      return VL53L9_ERROR_PLATFORM;
    }
    int IO_Write(uint16_t reg, const uint8_t *p_data, uint32_t size)
    {
      if ((p_data == nullptr) || (size == 0U) || (size > VL53L9_PLATFORM_WRITE_CHUNK_SIZE)) {
        return VL53L9_ERROR_PLATFORM;
      }
      if (dev_i2c != nullptr) {
        uint32_t offset = 0U;
        const uint32_t max_payload = (VL53L9_I2C_BUFFER_LEN - 2U) & ~3U;
        while (offset < size) {
          const uint32_t chunk = ((size - offset) > max_payload) ? max_payload : (size - offset);
          const uint16_t addr = (uint16_t)(reg + offset);
          dev_i2c->beginTransmission(address);
          dev_i2c->write((uint8_t)((addr >> 8) & 0xFFU));
          dev_i2c->write((uint8_t)(addr & 0xFFU));
          if (dev_i2c->write(&p_data[offset], (size_t)chunk) != chunk) {
            (void)dev_i2c->endTransmission(true);
            return VL53L9_ERROR_PLATFORM;
          }
          if (dev_i2c->endTransmission(true) != 0) {
            return VL53L9_ERROR_PLATFORM;
          }
          offset += chunk;
        }
        return VL53L9_ERROR_NONE;
      }
#if defined(I3C_SUPPORTED)
      if (dev_i3c != nullptr) {
        _tx_buf[0] = (uint8_t)((reg >> 8) & 0xFFU);
        _tx_buf[1] = (uint8_t)(reg & 0xFFU);
        memcpy(&_tx_buf[2], p_data, size);
        if (bus_property == I3C_PROPERTY_NONE) {
          if (dev_i3c->write(address, _tx_buf, size + 2U, VL53L9_I3C_TIMEOUT_MS) != 0) {
            dev_i3c->flushAllFifos();
            return VL53L9_ERROR_PLATFORM;
          }
        } else if (bus_property == I3C_PROPERTY_I2C_LEGACY) {
          if (dev_i3c->i2cWrite(i3c_static7, _tx_buf, size + 2U, VL53L9_I3C_TIMEOUT_MS) != 0) {
            dev_i3c->flushAllFifos();
            return VL53L9_ERROR_PLATFORM;
          }
        } else {
          return VL53L9_ERROR_PLATFORM;
        }
        return VL53L9_ERROR_NONE;
      }
#endif
      return VL53L9_ERROR_PLATFORM;
    }
    int IO_Wait(uint32_t delay_ms)
    {
      if (delay_ms < UINT32_MAX) {
        delay_ms++;
      }
      delay(delay_ms);
      return VL53L9_ERROR_NONE;
    }
    TwoWire *dev_i2c;
#if defined(I3C_SUPPORTED)
    I3CBus *dev_i3c;
#endif
    uint8_t address; /* 7-bit address */
#if defined(I3C_SUPPORTED)
    uint8_t i3c_static7;
    uint8_t i3c_dyn7;
#endif
    int xshut_pin;
    int sync_in_pin;
    bool initialized;
    vl53l9_device_t _dev;
#if defined(I3C_SUPPORTED)
    /* Register address (2 bytes) plus one payload chunk. */
    uint8_t _tx_buf[VL53L9_PLATFORM_WRITE_CHUNK_SIZE + 2U];
    vl53l9cx_i3c_bus_property_t bus_property;
#endif
};

#endif /* __VL53L9SENSOR_H__ */
