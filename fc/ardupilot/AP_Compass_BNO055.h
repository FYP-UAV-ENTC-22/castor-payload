/*
 * This file is free software: you can redistribute it and/or modify it
 * under the terms of the GNU General Public License as published by the
 * Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This file is distributed in the hope that it will be useful, but
 * WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License along
 * with this program.  If not, see <http://www.gnu.org/licenses/>.
 *
 * Magnetometer-only driver for the Bosch BNO055 9-axis sensor.
 *
 * The BNO055 is a fusion device, but in MAGONLY (non-fusion) mode it
 * behaves as a standalone magnetometer and exposes raw mag data, which is
 * what ArduPilot's EKF wants. The internal fusion engine is left unused.
 *
 * Register map per BST-BNO055-DS000-12 rev 1.2 (Nov 2014).
 */
#pragma once

#include "AP_Compass_config.h"

#if AP_COMPASS_BNO055_ENABLED

#include <AP_Common/AP_Common.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_HAL/I2CDevice.h>
#include <AP_Math/AP_Math.h>

#include "AP_Compass.h"
#include "AP_Compass_Backend.h"

/*
  Datasheet section 6.3.3: COM3 pin HIGH selects 0x29 (the datasheet
  default), LOW selects 0x28. Most breakout boards tie the pin (labelled
  ADR) low, so 0x28 is the more common address in practice. Both are
  probed by AP_Compass.
 */
#ifndef HAL_COMPASS_BNO055_I2C_ADDR
#define HAL_COMPASS_BNO055_I2C_ADDR 0x28
#endif

#ifndef HAL_COMPASS_BNO055_I2C_ADDR2
#define HAL_COMPASS_BNO055_I2C_ADDR2 0x29
#endif

class AP_Compass_BNO055 : public AP_Compass_Backend
{
public:
    static AP_Compass_Backend *probe(AP_HAL::OwnPtr<AP_HAL::I2CDevice> dev,
                                     bool force_external,
                                     enum Rotation rotation);

    void read() override;

    static constexpr const char *name = "BNO055";

private:
    AP_Compass_BNO055(AP_HAL::OwnPtr<AP_HAL::Device> dev,
                      bool force_external,
                      enum Rotation rotation);

    bool _check_whoami();
    bool _select_page(uint8_t page);
    bool _set_opr_mode(uint8_t mode);
    void timer();
    bool init();

    AP_HAL::OwnPtr<AP_HAL::Device> _dev;

    enum Rotation _rotation;
    uint8_t _instance;
    bool _force_external:1;
};

#endif  // AP_COMPASS_BNO055_ENABLED
