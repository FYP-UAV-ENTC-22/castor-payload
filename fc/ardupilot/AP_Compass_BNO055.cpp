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
 */
#include "AP_Compass_BNO055.h"

#if AP_COMPASS_BNO055_ENABLED

#include <stdio.h>
#include <utility>

#include <AP_HAL/AP_HAL.h>
#include <AP_HAL/utility/sparse-endian.h>
#include <AP_Math/AP_Math.h>

// ---- page 0 registers ----
#define BNO055_REG_CHIP_ID        0x00
#define BNO055_REG_PAGE_ID        0x07   // present on both pages
#define BNO055_REG_MAG_DATA_X_LSB 0x0E
#define BNO055_REG_UNIT_SEL       0x3B
#define BNO055_REG_OPR_MODE       0x3D
#define BNO055_REG_PWR_MODE       0x3E
#define BNO055_REG_SYS_TRIGGER    0x3F

// ---- page 1 registers ----
#define BNO055_REG_MAG_CONFIG     0x09

#define BNO055_CHIP_ID_VAL        0xA0

// OPR_MODE values (datasheet table 3-5)
#define BNO055_OPR_MODE_CONFIG    0x00
#define BNO055_OPR_MODE_MAGONLY   0x02

// PWR_MODE
#define BNO055_PWR_MODE_NORMAL    0x00

/*
  MAG_CONFIG (page 1, 0x09), datasheet table 3-10:
    bits <2:0> data output rate: 111b = 30Hz (the maximum)
    bits <4:3> operation mode:   11b  = High Accuracy
    bits <6:5> power mode:       00b  = Normal
 */
#define BNO055_MAG_ODR_30HZ       0x07
#define BNO055_MAG_OPMODE_HIGHACC (0x03 << 3)
#define BNO055_MAG_PWR_NORMAL     (0x00 << 5)
#define BNO055_MAG_CONFIG_VAL     (BNO055_MAG_PWR_NORMAL | \
                                   BNO055_MAG_OPMODE_HIGHACC | \
                                   BNO055_MAG_ODR_30HZ)

/*
  Mode switch timings, datasheet table 3-6:
    CONFIGMODE -> any operation mode : 7ms
    any operation mode -> CONFIGMODE : 19ms
  Margin added, since a short delay here is the usual cause of a driver
  that only works intermittently.
 */
#define BNO055_MODE_SWITCH_TO_CONFIG_MS 25
#define BNO055_MODE_SWITCH_FROM_CONFIG_MS 10

/*
  Magnetometer scaling, datasheet section 3.6.1: 1 microtesla = 16 LSB.
  ArduPilot works in milligauss, and 1 microtesla = 10 milligauss, so
  milligauss = raw * 10 / 16 = raw * 0.625.
 */
#define BNO055_MAG_SCALE_MGAUSS   0.625f

// sample period for the periodic callback, matching the 30Hz ODR
#define BNO055_SAMPLE_PERIOD_US   (1000000UL / 30UL)

extern const AP_HAL::HAL &hal;

AP_Compass_Backend *AP_Compass_BNO055::probe(AP_HAL::OwnPtr<AP_HAL::I2CDevice> dev,
                                             bool force_external,
                                             enum Rotation rotation)
{
    if (!dev) {
        return nullptr;
    }

    AP_Compass_BNO055 *sensor = new AP_Compass_BNO055(std::move(dev), force_external, rotation);
    if (!sensor || !sensor->init()) {
        delete sensor;
        return nullptr;
    }

    return sensor;
}

AP_Compass_BNO055::AP_Compass_BNO055(AP_HAL::OwnPtr<AP_HAL::Device> dev,
                                     bool force_external,
                                     enum Rotation rotation)
    : _dev(std::move(dev))
    , _rotation(rotation)
    , _force_external(force_external)
{
}

bool AP_Compass_BNO055::_select_page(uint8_t page)
{
    return _dev->write_register(BNO055_REG_PAGE_ID, page);
}

bool AP_Compass_BNO055::_set_opr_mode(uint8_t mode)
{
    if (!_dev->write_register(BNO055_REG_OPR_MODE, mode)) {
        return false;
    }
    if (mode == BNO055_OPR_MODE_CONFIG) {
        hal.scheduler->delay(BNO055_MODE_SWITCH_TO_CONFIG_MS);
    } else {
        hal.scheduler->delay(BNO055_MODE_SWITCH_FROM_CONFIG_MS);
    }
    return true;
}

bool AP_Compass_BNO055::_check_whoami()
{
    uint8_t chip_id;

    // the chip ID lives on page 0; a previous user of the bus may have
    // left page 1 selected
    if (!_select_page(0)) {
        return false;
    }
    if (!_dev->read_registers(BNO055_REG_CHIP_ID, &chip_id, 1)) {
        return false;
    }
    return chip_id == BNO055_CHIP_ID_VAL;
}

bool AP_Compass_BNO055::init()
{
    _dev->get_semaphore()->take_blocking();

    _dev->set_retries(10);

    if (!_check_whoami()) {
        goto fail;
    }

    // drop to CONFIGMODE before touching configuration registers
    if (!_set_opr_mode(BNO055_OPR_MODE_CONFIG)) {
        goto fail;
    }

    if (!_dev->write_register(BNO055_REG_PWR_MODE, BNO055_PWR_MODE_NORMAL)) {
        goto fail;
    }

    /*
      MAG_CONFIG must be written while in CONFIGMODE. The datasheet's note
      that it "can only be changed in sensor mode" refers to the fusion
      modes, which drive the magnetometer settings themselves. Writing it
      from MAGONLY is silently ignored: the register reads back as its
      0x0B reset default. Verified on hardware.

      The value does persist across the subsequent switch to MAGONLY.
     */
    {
        uint8_t mag_config = 0;
        if (!_select_page(1) ||
            !_dev->write_register(BNO055_REG_MAG_CONFIG, BNO055_MAG_CONFIG_VAL) ||
            !_dev->read_registers(BNO055_REG_MAG_CONFIG, &mag_config, 1)) {
            _select_page(0);
            goto fail;
        }
        if (!_select_page(0)) {
            goto fail;
        }
        // verify the configuration actually took, rather than assuming it
        if (mag_config != BNO055_MAG_CONFIG_VAL) {
            goto fail;
        }
    }

    // now leave CONFIGMODE for magnetometer-only operation
    if (!_set_opr_mode(BNO055_OPR_MODE_MAGONLY)) {
        goto fail;
    }

    {
        // confirm we really are sitting in MAGONLY
        uint8_t opr_mode = 0;
        if (!_dev->read_registers(BNO055_REG_OPR_MODE, &opr_mode, 1) ||
            (opr_mode & 0x0F) != BNO055_OPR_MODE_MAGONLY) {
            goto fail;
        }
    }

    // lower retries for runtime
    _dev->set_retries(3);

    _dev->get_semaphore()->give();

    _dev->set_device_type(DEVTYPE_BNO055);
    if (!register_compass(_dev->get_bus_id(), _instance)) {
        return false;
    }
    set_dev_id(_instance, _dev->get_bus_id());

    printf("%s found on bus %u id %u address 0x%02x\n", name,
           _dev->bus_num(), _dev->get_bus_id(), _dev->get_bus_address());

    set_rotation(_instance, _rotation);

    if (_force_external) {
        set_external(_instance, true);
    }

    _dev->register_periodic_callback(BNO055_SAMPLE_PERIOD_US,
        FUNCTOR_BIND_MEMBER(&AP_Compass_BNO055::timer, void));

    return true;

 fail:
    _dev->get_semaphore()->give();
    return false;
}

void AP_Compass_BNO055::timer()
{
    struct PACKED {
        le16_t rx;
        le16_t ry;
        le16_t rz;
    } buffer;

    // MAG_DATA_X_LSB..MAG_DATA_Z_MSB, 6 bytes, little endian, signed 16 bit
    if (!_dev->read_registers(BNO055_REG_MAG_DATA_X_LSB,
                              (uint8_t *)&buffer, sizeof(buffer))) {
        return;
    }

    const int16_t x = static_cast<int16_t>(le16toh(buffer.rx));
    const int16_t y = static_cast<int16_t>(le16toh(buffer.ry));
    const int16_t z = static_cast<int16_t>(le16toh(buffer.rz));

    // an all-zero sample means the magnetometer has not produced data yet
    if (x == 0 && y == 0 && z == 0) {
        return;
    }

    Vector3f field{x * BNO055_MAG_SCALE_MGAUSS,
                   y * BNO055_MAG_SCALE_MGAUSS,
                   z * BNO055_MAG_SCALE_MGAUSS};

    accumulate_sample(field, _instance, 10);
}

void AP_Compass_BNO055::read()
{
    drain_accumulated_samples(_instance);
}

#endif  // AP_COMPASS_BNO055_ENABLED
