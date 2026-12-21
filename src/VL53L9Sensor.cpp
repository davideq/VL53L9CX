/**
 ******************************************************************************
 * @file    VL53L9Sensor.cpp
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

#include "VL53L9Sensor.h"
#include <string.h>

#if defined(I3C_SUPPORTED)
/** Constructor
  * @param i3c helper object handling the I3C peripheral
  * @param xshut_pin pin wired to XSHUT, -1 if not connected
  * @param sync_in_pin pin wired to SYNC_IN, -1 if not connected
  * @param vdda analog supply voltage the part is wired to
  * @param vddio I/O supply voltage the part is wired to
  * @param ext_clock external clock frequency in Hz, 0 if internal
  */
VL53L9Sensor::VL53L9Sensor(I3CBus *i3c,
                           int xshut_pin,
                           int sync_in_pin,
                           vl53l9_vdda_t vdda,
                           vl53l9_vddio_t vddio,
                           uint32_t ext_clock)
  : xshut_pin(xshut_pin),
    sync_in_pin(sync_in_pin),
    initialized(false)
{
  memset((void *)&_dev, 0, sizeof(_dev));

  _dev.address = VL53L9_I3C_STATIC_ADDRESS;
  _dev.vdda = vdda;
  _dev.vddio = vddio;
  _dev.ext_clock = ext_clock;

  _dev.Read = VL53L9_io_read;
  _dev.Write = VL53L9_io_write;
  _dev.Wait = VL53L9_io_wait;
  _dev.handle = (void *)this;

  dev_i2c = nullptr;
  dev_i3c = i3c;

  address = VL53L9_I3C_STATIC_ADDRESS;
  i3c_static7 = VL53L9_I3C_STATIC_ADDRESS;
  i3c_dyn7 = 0;
  bus_property = I3C_PROPERTY_NONE;
}
#endif /* I3C_SUPPORTED */

/** Constructor
  * @param i2c object of an helper class which handles the I2C peripheral
  * @param xshut_pin pin wired to XSHUT, -1 if not connected
  * @param sync_in_pin pin wired to SYNC_IN, -1 if not connected
  * @param vdda analog supply voltage the part is wired to
  * @param vddio I/O supply voltage the part is wired to
  * @param ext_clock external clock frequency in Hz, 0 if internal
  */
VL53L9Sensor::VL53L9Sensor(TwoWire *i2c,
                           int xshut_pin,
                           int sync_in_pin,
                           vl53l9_vdda_t vdda,
                           vl53l9_vddio_t vddio,
                           uint32_t ext_clock)
  : xshut_pin(xshut_pin),
    sync_in_pin(sync_in_pin),
    initialized(false)
{
  memset((void *)&_dev, 0, sizeof(_dev));

  _dev.address = VL53L9_I2C_ADDRESS;
  _dev.vdda = vdda;
  _dev.vddio = vddio;
  _dev.ext_clock = ext_clock;

  _dev.Read = VL53L9_io_read;
  _dev.Write = VL53L9_io_write;
  _dev.Wait = VL53L9_io_wait;
  _dev.handle = (void *)this;

  dev_i2c = i2c;
#if defined(I3C_SUPPORTED)
  dev_i3c = nullptr;
  i3c_static7 = VL53L9_I2C_ADDRESS;
  i3c_dyn7 = 0;
  bus_property = I3C_PROPERTY_NONE;
#endif

  address = VL53L9_I2C_ADDRESS;
}

/**
  * @brief Configure the XSHUT and SYNC_IN pins and reset the device through XSHUT.
  * @note SYNC_IN, if connected, is driven HIGH (idle level). After this call the
  *       device answers at its default static address.
  * @return VL53L9_ERROR_NONE.
  */
int VL53L9Sensor::begin()
{
  if (xshut_pin >= 0) {
    pinMode(xshut_pin, OUTPUT);
  }

  /* SYNC_IN is active low: drive it high so that no frame is triggered. */
  if (sync_in_pin >= 0) {
    pinMode(sync_in_pin, OUTPUT);
    digitalWrite(sync_in_pin, HIGH);
  }

  reset();

  return VL53L9_ERROR_NONE;
}

/**
  * @brief Boot the device and upload the firmware patch.
  * @note The device must be in its post-reset state: call begin() or reset() before,
  *       otherwise the boot sequence times out. Without XSHUT, the device is in this
  *       state only after a power-up.
  * @note I3C: the dynamic address must be set with setDynAddress() before.
  * @return VL53L9_ERROR_NONE on success, VL53L9_ERROR_INVALID_STATE if no dynamic
  *         address is set on I3C, a VL53L9_ERROR_* code otherwise.
  */
int VL53L9Sensor::init()
{
  int ret;
  uint32_t id = 0;

  if (dev_i2c == nullptr) {
#if defined(I3C_SUPPORTED)
    if (dev_i3c == nullptr) {
      return VL53L9_ERROR_PLATFORM;
    }
    if (i3c_dyn7 == 0U) {
      return VL53L9_ERROR_INVALID_STATE;
    }
#else
    return VL53L9_ERROR_PLATFORM;
#endif
  }

  /* Confirm the target answers at its address before booting it. */
  ret = vl53l9_get_device_id(&_dev, &id);
  if (ret != VL53L9_ERROR_NONE) {
    return ret;
  }

  ret = vl53l9_init(&_dev);
  if (ret != VL53L9_ERROR_NONE) {
    return ret;
  }

  initialized = true;

  return VL53L9_ERROR_NONE;
}

/**
  * @brief Stop streaming, power the device down through XSHUT and release the pins.
  * @return VL53L9_ERROR_NONE.
  */
int VL53L9Sensor::end()
{
  if (initialized) {
    (void)vl53l9_stop(&_dev);
  }

  off();
  initialized = false;

  if (xshut_pin >= 0) {
    pinMode(xshut_pin, INPUT);
  }
  if (sync_in_pin >= 0) {
    pinMode(sync_in_pin, INPUT);
  }

  return VL53L9_ERROR_NONE;
}

/**
  * @brief Release XSHUT and wait for the device to be ready.
  * @note The pin is configured by begin().
  * @return void
  */
void VL53L9Sensor::on()
{
  if (xshut_pin >= 0) {
    digitalWrite(xshut_pin, HIGH);
    delay(VL53L9_XSHUT_DELAY_MS);
  }
}

/**
  * @brief Assert XSHUT to power the device down.
  * @note The pin is configured by begin(). The device loses its dynamic address and
  *       any static address set with setComConfig(): the instance gets back to the
  *       default address.
  * @return void
  */
void VL53L9Sensor::off()
{
  if (xshut_pin >= 0) {
    digitalWrite(xshut_pin, LOW);
    delay(VL53L9_XSHUT_DELAY_MS);

    address = VL53L9_I3C_STATIC_ADDRESS;
    _dev.address = VL53L9_I3C_STATIC_ADDRESS;
#if defined(I3C_SUPPORTED)
    i3c_static7 = VL53L9_I3C_STATIC_ADDRESS;
    i3c_dyn7 = 0;
#endif
  }
}

/**
  * @brief Pulse XSHUT to force a hardware reset of the device.
  * @return void
  */
void VL53L9Sensor::reset()
{
  off();
  on();
}

/**
  * @brief Drive the SYNC_IN pin of the device.
  * @param level Logic level to be applied: HIGH is the idle level, LOW triggers a new
  *              frame when the device is in slave synchronization mode.
  * @return VL53L9_ERROR_NONE on success, VL53L9_ERROR_INVALID_PARAM if the pin is not
  *         configured or the level is not HIGH/LOW.
  */
int VL53L9Sensor::setSyncIn(uint8_t level)
{
  if ((sync_in_pin < 0) || ((level != LOW) && (level != HIGH))) {
    return VL53L9_ERROR_INVALID_PARAM;
  }

  digitalWrite(sync_in_pin, level);

  return VL53L9_ERROR_NONE;
}

/**
  * @brief Read the logic level of the SYNC_IN pin.
  * @param p_level Pointer to the variable where HIGH or LOW will be stored.
  * @return VL53L9_ERROR_NONE on success, VL53L9_ERROR_INVALID_PARAM if the pin is not
  *         configured or p_level is NULL.
  */
int VL53L9Sensor::getSyncIn(uint8_t *p_level)
{
  if ((sync_in_pin < 0) || (p_level == nullptr)) {
    return VL53L9_ERROR_INVALID_PARAM;
  }

  *p_level = (uint8_t)digitalRead(sync_in_pin);

  return VL53L9_ERROR_NONE;
}

#if defined(I3C_SUPPORTED)
/**
  * @brief Get the 7-bit I3C static address of the device, to be used by SETDASA.
  * @return 7-bit static address.
  */
uint8_t VL53L9Sensor::getStaticAddress() const
{
  return i3c_static7;
}

/**
  * @brief Get the 7-bit I3C dynamic address set with setDynAddress().
  * @return 7-bit dynamic address, 0 if not set yet or after a reset.
  */
uint8_t VL53L9Sensor::getDynAddress() const
{
  return i3c_dyn7;
}

/**
  * @brief Set the 7-bit I3C dynamic address used for the next I3C transfers.
  * @param dyn_address 7-bit dynamic address assigned to the device on the bus by the
  *        application (SETDASA or ENTDAA), in the range 0x08 to 0x77.
  * @note It does not access the device: call it after the dynamic address assignment
  *       and before init().
  * @return VL53L9_ERROR_NONE on success, VL53L9_ERROR_INVALID_PARAM if the bus is not
  *         I3C or the address is not valid.
  */
int VL53L9Sensor::setDynAddress(uint8_t dyn_address)
{
  if ((dev_i3c == nullptr) || (dyn_address < 0x08U) || (dyn_address > 0x77U)) {
    return VL53L9_ERROR_INVALID_PARAM;
  }

  address = dyn_address;
  _dev.address = dyn_address;
  i3c_dyn7 = dyn_address;

  return VL53L9_ERROR_NONE;
}

/**
  * @brief Select the transfer mode used on the I3C bus.
  * @param property I3C_PROPERTY_NONE for I3C private transfers at the dynamic address,
  *        I3C_PROPERTY_I2C_LEGACY for legacy I2C transfers at the static address.
  * @note The legacy mode allows to access the device before the dynamic address
  *       assignment, for instance to change its static address with setComConfig().
  *       It requires the I3C bus to be configured as a mixed bus.
  * @return VL53L9_ERROR_NONE on success, VL53L9_ERROR_INVALID_PARAM if the bus is not
  *         I3C or the property is not valid.
  */
int VL53L9Sensor::setI3CBusProperty(vl53l9cx_i3c_bus_property_t property)
{
  if ((dev_i3c == nullptr) ||
      ((property != I3C_PROPERTY_NONE) && (property != I3C_PROPERTY_I2C_LEGACY))) {
    return VL53L9_ERROR_INVALID_PARAM;
  }

  bus_property = property;

  return VL53L9_ERROR_NONE;
}

/**
  * @brief Get the transfer mode used on the I3C bus.
  * @return I3C_PROPERTY_NONE or I3C_PROPERTY_I2C_LEGACY.
  */
vl53l9cx_i3c_bus_property_t VL53L9Sensor::getI3CBusProperty() const
{
  return bus_property;
}
#endif

/**
  * @brief Get the model identifier of the device.
  * @param p_id Pointer to the variable where the identifier will be stored.
  * @return VL53L9_ERROR_NONE on success, a VL53L9_ERROR_* code otherwise.
  */
int VL53L9Sensor::getDeviceId(uint32_t *p_id)
{
  return vl53l9_get_device_id(&_dev, p_id);
}

/**
  * @brief Get the raw calibration data, meant to be fed to the post-processing pipeline.
  * @param p_buffer Buffer of VL53L9_CALIB_DATA_SIZE bytes where the data will be stored.
  * @return VL53L9_ERROR_NONE on success, a VL53L9_ERROR_* code otherwise.
  */
int VL53L9Sensor::getCalibData(uint8_t *p_buffer)
{
  return vl53l9_get_calib_data(&_dev, p_buffer);
}

/**
  * @brief Get the error status of the device.
  * @param p_status Pointer to the structure where the status will be stored.
  * @return VL53L9_ERROR_NONE on success, a VL53L9_ERROR_* code otherwise.
  */
int VL53L9Sensor::getStatus(vl53l9_status_t *p_status)
{
  return vl53l9_get_status(&_dev, p_status);
}

/**
  * @brief Get the static address and the I3C instance ID stored in the device.
  * @param p_address_7bit Pointer to the variable where the 7-bit static address will be stored.
  * @param p_instance_id Pointer to the variable where the 4-bit I3C instance ID will be stored.
  * @return VL53L9_ERROR_NONE on success, a VL53L9_ERROR_* code otherwise.
  */
int VL53L9Sensor::getComConfig(uint8_t *p_address_7bit, uint8_t *p_instance_id)
{
  return vl53l9_get_com_config(&_dev, p_address_7bit, p_instance_id);
}

/**
  * @brief Set the static address and the I3C instance ID of the device.
  * @param address_7bit New 7-bit static address, in the range 0x08 to 0x77.
  * @param instance_id I3C instance ID, encoded over 4 bits.
  * @note I2C: the device answers at the new address immediately.
  *       I3C: the running session keeps using the dynamic address, the new static
  *       address takes effect at the next SETDASA and is returned by getStaticAddress().
  *       The address is stored in a register: a reset through XSHUT restores the default.
  * @return VL53L9_ERROR_NONE on success, VL53L9_ERROR_INVALID_PARAM if the address is out
  *         of range, a VL53L9_ERROR_* code otherwise.
  */
int VL53L9Sensor::setComConfig(uint8_t address_7bit, uint8_t instance_id)
{
  int ret;

  if ((address_7bit < 0x08U) || (address_7bit > 0x77U)) {
    return VL53L9_ERROR_INVALID_PARAM;
  }

  ret = vl53l9_set_com_config(&_dev, address_7bit, instance_id);
  if (ret != VL53L9_ERROR_NONE) {
    return ret;
  }

  if (dev_i2c != nullptr) {
    address = address_7bit;
    _dev.address = address_7bit;
  }
#if defined(I3C_SUPPORTED)
  /* Keep getStaticAddress() usable for the next SETDASA. */
  i3c_static7 = address_7bit;
#endif

  return VL53L9_ERROR_NONE;
}

/**
  * @brief Get the hardware configuration (output interface, signaling and CSI-2 settings).
  * @param p_config Pointer to the structure where the configuration will be stored.
  * @return VL53L9_ERROR_NONE on success, a VL53L9_ERROR_* code otherwise.
  */
int VL53L9Sensor::getHwConfig(vl53l9_hw_config_t *p_config)
{
  return vl53l9_get_hw_config(&_dev, p_config);
}

/**
  * @brief Set the hardware configuration (output interface, signaling and CSI-2 settings).
  * @param config Hardware configuration to be applied.
  * @return VL53L9_ERROR_NONE on success, a VL53L9_ERROR_* code otherwise.
  */
int VL53L9Sensor::setHwConfig(vl53l9_hw_config_t config)
{
  return vl53l9_set_hw_config(&_dev, config);
}

/**
  * @brief Get the current power mode of the device.
  * @param p_mode Pointer to the variable where the power mode will be stored.
  * @return VL53L9_ERROR_NONE on success, a VL53L9_ERROR_* code otherwise.
  */
int VL53L9Sensor::getPowerMode(vl53l9_power_mode_t *p_mode)
{
  return vl53l9_get_power_mode(&_dev, p_mode);
}

/**
  * @brief Set the power mode of the device.
  * @param mode Power mode to be applied.
  * @return VL53L9_ERROR_NONE on success, a VL53L9_ERROR_* code otherwise.
  */
int VL53L9Sensor::setPowerMode(vl53l9_power_mode_t mode)
{
  return vl53l9_set_power_mode(&_dev, mode);
}

/**
  * @brief Get the current synchronization mode of the device.
  * @param p_mode Pointer to the variable where the synchronization mode will be stored.
  * @return VL53L9_ERROR_NONE on success, a VL53L9_ERROR_* code otherwise.
  */
int VL53L9Sensor::getSyncMode(vl53l9_sync_mode_t *p_mode)
{
  return vl53l9_get_sync_mode(&_dev, p_mode);
}

/**
  * @brief Set the synchronization mode of the device (slave, manual or autonomous).
  * @param mode Synchronization mode to be applied.
  * @return VL53L9_ERROR_NONE on success, a VL53L9_ERROR_* code otherwise.
  */
int VL53L9Sensor::setSyncMode(vl53l9_sync_mode_t mode)
{
  return vl53l9_set_sync_mode(&_dev, mode);
}

/**
  * @brief Get the current frame period in microseconds.
  * @param p_frame_period_us Pointer to the variable where the frame period will be stored.
  * @return VL53L9_ERROR_NONE on success, a VL53L9_ERROR_* code otherwise.
  */
int VL53L9Sensor::getFramePeriod(uint32_t *p_frame_period_us)
{
  return vl53l9_get_frame_period(&_dev, p_frame_period_us);
}

/**
  * @brief Set the frame period of the device.
  * @param frame_period_us Frame period in microseconds, between 10 ms and 1 s.
  * @note This setting is relevant only in autonomous synchronization mode.
  * @return VL53L9_ERROR_NONE on success, a VL53L9_ERROR_* code otherwise.
  */
int VL53L9Sensor::setFramePeriod(uint32_t frame_period_us)
{
  return vl53l9_set_frame_period(&_dev, frame_period_us);
}

/**
  * @brief Get the active context of the device.
  * @param p_context Pointer to the variable where the active context will be stored.
  * @return VL53L9_ERROR_NONE on success, a VL53L9_ERROR_* code otherwise.
  */
int VL53L9Sensor::getContext(vl53l9_context_t *p_context)
{
  return vl53l9_get_context(&_dev, p_context);
}

/**
  * @brief Select the active context of the device.
  * @param context Context to be selected.
  * @return VL53L9_ERROR_NONE on success, a VL53L9_ERROR_* code otherwise.
  */
int VL53L9Sensor::setContext(vl53l9_context_t context)
{
  return vl53l9_set_context(&_dev, context);
}

/**
  * @brief Get the binning factor of a given context.
  * @param context Selected context.
  * @param p_binning Pointer to the variable where the binning factor will be stored.
  * @return VL53L9_ERROR_NONE on success, a VL53L9_ERROR_* code otherwise.
  */
int VL53L9Sensor::getBinning(vl53l9_context_t context, uint8_t *p_binning)
{
  return vl53l9_get_binning(&_dev, context, p_binning);
}

/**
  * @brief Set the binning factor of a given context.
  * @param context Selected context.
  * @param binning Binning factor, accepted values are 2, 3, 4, 6, 8, 12 and 24.
  * @return VL53L9_ERROR_NONE on success, a VL53L9_ERROR_* code otherwise.
  */
int VL53L9Sensor::setBinning(vl53l9_context_t context, uint8_t binning)
{
  return vl53l9_set_binning(&_dev, context, binning);
}

/**
  * @brief Get the exposure time of a given context.
  * @param context Selected context.
  * @param p_exposure_ms Pointer to the variable where the exposure time in ms will be stored.
  * @return VL53L9_ERROR_NONE on success, a VL53L9_ERROR_* code otherwise.
  */
int VL53L9Sensor::getExposure(vl53l9_context_t context, uint16_t *p_exposure_ms)
{
  return vl53l9_get_exposure(&_dev, context, p_exposure_ms);
}

/**
  * @brief Set the exposure time of a given context.
  * @param context Selected context.
  * @param exposure_ms Exposure time in milliseconds.
  * @return VL53L9_ERROR_NONE on success, a VL53L9_ERROR_* code otherwise.
  */
int VL53L9Sensor::setExposure(vl53l9_context_t context, uint16_t exposure_ms)
{
  return vl53l9_set_exposure(&_dev, context, exposure_ms);
}

/**
  * @brief Get the dynamic SPAD selection (DSS) mode of a given context.
  * @param context Selected context.
  * @param p_mode Pointer to the variable where the DSS mode will be stored.
  * @return VL53L9_ERROR_NONE on success, a VL53L9_ERROR_* code otherwise.
  */
int VL53L9Sensor::getDss(vl53l9_context_t context, vl53l9_dss_mode_t *p_mode)
{
  return vl53l9_get_dss(&_dev, context, p_mode);
}

/**
  * @brief Set the dynamic SPAD selection (DSS) mode of a given context.
  * @param context Selected context.
  * @param mode DSS mode to be applied.
  * @return VL53L9_ERROR_NONE on success, a VL53L9_ERROR_* code otherwise.
  */
int VL53L9Sensor::setDss(vl53l9_context_t context, vl53l9_dss_mode_t mode)
{
  return vl53l9_set_dss(&_dev, context, mode);
}

/**
  * @brief Get the default DSS initialization LUT index.
  * @param p_index Pointer to the variable where the index will be stored.
  * @return VL53L9_ERROR_NONE on success, a VL53L9_ERROR_* code otherwise.
  */
int VL53L9Sensor::getDssDefaultIndex(uint8_t *p_index)
{
  return vl53l9_get_dss_default_index(&_dev, p_index);
}

/**
  * @brief Set the default DSS initialization LUT index.
  * @param index Index in [0, 9], values in [7, 9] are reserved for VL53L9_DSS_DISABLE.
  * @return VL53L9_ERROR_NONE on success, a VL53L9_ERROR_* code otherwise.
  */
int VL53L9Sensor::setDssDefaultIndex(uint8_t index)
{
  return vl53l9_set_dss_default_index(&_dev, index);
}

/**
  * @brief Apply a ranging profile (sync mode, power mode, frame period, binning, etc.).
  * @param p_profile Pointer to the profile, for example an entry of g_ranging_profiles[].
  * @note The device must be in standby mode.
  * @return 0 on success, -1 otherwise.
  */
int VL53L9Sensor::setProfile(vl53l9_profile_t *p_profile)
{
  return vl53l9_utils_set_profile(&_dev, p_profile);
}

/**
  * @brief Start streaming.
  * @return VL53L9_ERROR_NONE on success, a VL53L9_ERROR_* code otherwise.
  */
int VL53L9Sensor::start()
{
  return vl53l9_start(&_dev);
}

/**
  * @brief Stop streaming.
  * @return VL53L9_ERROR_NONE on success, a VL53L9_ERROR_* code otherwise.
  */
int VL53L9Sensor::stop()
{
  return vl53l9_stop(&_dev);
}

/**
  * @brief Trigger a new frame when streaming in manual synchronization mode.
  * @return VL53L9_ERROR_NONE on success, a VL53L9_ERROR_* code otherwise.
  */
int VL53L9Sensor::triggerFrame()
{
  return vl53l9_trigger_frame(&_dev);
}

/**
  * @brief Check whether a frame is ready to be read.
  * @param p_is_ready Pointer to the variable set to a non-zero value when a frame is ready.
  * @return VL53L9_ERROR_NONE on success, a VL53L9_ERROR_* code otherwise.
  */
int VL53L9Sensor::pollFrame(uint8_t *p_is_ready)
{
  return vl53l9_poll_frame(&_dev, p_is_ready);
}

/**
  * @brief Read the raw data of the ready frame and acknowledge it.
  * @param p_buffer Pointer to the buffer where the raw data will be stored.
  * @param size Size of the buffer in bytes, it must match getRawBufferSize().
  *             0 acknowledges the frame without reading it.
  * @return VL53L9_ERROR_NONE on success, a VL53L9_ERROR_* code otherwise.
  */
int VL53L9Sensor::getFrame(uint8_t *p_buffer, uint16_t size)
{
  return vl53l9_get_frame(&_dev, p_buffer, size);
}

/**
  * @brief Get the buffer size required to store a raw frame.
  * @param binning Binning factor.
  * @param dss_mode Dynamic SPAD selection mode.
  * @param p_size Pointer to the variable where the buffer size will be stored.
  * @return VL53L9_ERROR_NONE on success, a VL53L9_ERROR_* code otherwise.
  */
int VL53L9Sensor::getRawBufferSize(uint8_t binning, vl53l9_dss_mode_t dss_mode, uint16_t *p_size)
{
  return vl53l9_get_raw_buffer_size(binning, dss_mode, p_size);
}

/**
  * @brief Get the output frame resolution for a given binning factor.
  * @param binning Binning factor.
  * @param p_width Pointer to the variable where the frame width will be stored.
  * @param p_height Pointer to the variable where the frame height will be stored.
  * @note The width and height values do not include the cropped area.
  * @return 0 on success, -1 otherwise.
  */
int VL53L9Sensor::getResolution(uint8_t binning, uint8_t *p_width, uint8_t *p_height)
{
  return vl53l9_utils_get_resolution(binning, p_width, p_height);
}

/**
  * @brief Parse a raw frame buffer and fill the frame structure.
  * @param p_buffer Pointer to the buffer containing the raw frame.
  * @param size Size of the buffer in bytes.
  * @param p_frame Pointer to the frame structure to be filled.
  * @return 0 on success, -1 otherwise.
  */
int VL53L9Sensor::parseFrame(uint8_t *p_buffer, size_t size, vl53l9_frame_t *p_frame)
{
  return vl53l9_utils_parse_frame(p_buffer, size, p_frame);
}

/**
  * @brief Driver read callback, forwarded to VL53L9Sensor::IO_Read().
  * @param handle Pointer to the VL53L9Sensor instance.
  * @param reg Address of the first register to be read.
  * @param p_data Pointer to the buffer where the data will be stored.
  * @param size Number of bytes to be read.
  * @return 0 on success, -1 otherwise.
  */
int VL53L9_io_read(void *handle, uint16_t reg, uint8_t *p_data, uint32_t size)
{
  return ((VL53L9Sensor *)handle)->IO_Read(reg, p_data, size);
}

/**
  * @brief Driver write callback, forwarded to VL53L9Sensor::IO_Write().
  * @param handle Pointer to the VL53L9Sensor instance.
  * @param reg Address of the first register to be written.
  * @param p_data Pointer to the data to be written.
  * @param size Number of bytes to be written.
  * @return 0 on success, -1 otherwise.
  */
int VL53L9_io_write(void *handle, uint16_t reg, const uint8_t *p_data, uint32_t size)
{
  return ((VL53L9Sensor *)handle)->IO_Write(reg, p_data, size);
}

/**
  * @brief Driver wait callback, forwarded to VL53L9Sensor::IO_Wait().
  * @param handle Pointer to the VL53L9Sensor instance.
  * @param delay_ms Minimum time to wait in milliseconds.
  * @return 0.
  */
int VL53L9_io_wait(void *handle, uint32_t delay_ms)
{
  return ((VL53L9Sensor *)handle)->IO_Wait(delay_ms);
}
