#include "SIM_config.h"

#if AP_SIM_RF_TOFSENSEF_I2C_ENABLED

#include "SIM_RF_TOFSenseF_I2C.h"

#include <stdio.h>

#include <GCS_MAVLink/GCS.h>

void SITL::TOFSenseF_I2C::update(const class Aircraft &aircraft)
{
    const uint32_t now_ms = AP_HAL::millis();
    if (last_update_ms - now_ms < 50) {
        return;
    }
    last_update_ms = now_ms;

    range = aircraft.rangefinder_range();
}

int SITL::TOFSenseF_I2C::rdwr(I2C::i2c_rdwr_ioctl_data *&data)
{
    if (data->nmsgs != 1) {
        AP_HAL::panic("TOFSenseF: only ever expect a single message from driver");
    }

    switch (data->msgs[0].flags) {
    case I2C_RDWR:
        return SITL::TOFSenseF_I2C::take_reading(data);
    case I2C_M_RD:
        return SITL::TOFSenseF_I2C::read_data(data);
    default:
        break;
    }
    AP_HAL::panic("TOFSenseF: unexpected message flags");
}

int SITL::TOFSenseF_I2C::take_reading(I2C::i2c_rdwr_ioctl_data *&data)
{
    auto msg = data->msgs[0];
    if (msg.flags != I2C_RDWR) {
        AP_HAL::panic("TOFSenseF: expected a write");
    }

    if (msg.len != 2) {
        AP_HAL::panic("TOFSenseF: invalid write length");
    }

    if (msg.buf[0] != 0x24) {  // get distance
        AP_HAL::panic("TOFSenseF: expected distance register");
    }

    if (msg.buf[1] != 0x28) {  // get signal status
        AP_HAL::panic("TOFSenseF: expected signal status register");
    }

    reading_requested = true;

    return 0;
}

int SITL::TOFSenseF_I2C::read_data(I2C::i2c_rdwr_ioctl_data *&data)
{
    if (!reading_requested) {
        AP_HAL::panic("TOFSenseF: request to read data when none requested");
    }

    auto msg = data->msgs[0];

    if (msg.flags != I2C_M_RD) {
        AP_HAL::panic("TOFSenseF: expected a read");
    }

    if (msg.len != 8) {
        AP_HAL::panic("TOFSenseF: invalid read length");
    }

    put_le32_ptr(&msg.buf[0], uint32_t(range*1000));  // m -> mm

    // 1 here means healthy, 2 here is current signal strength
    const uint32_t signal_strength_and_status = (2U<<16 | 1);
    put_le32_ptr(&msg.buf[4], signal_strength_and_status);

    return 0;
}

#endif  // AP_SIM_RF_TOFSENSEF_I2C_ENABLED
