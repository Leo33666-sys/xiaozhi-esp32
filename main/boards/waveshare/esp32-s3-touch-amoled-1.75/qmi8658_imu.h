#ifndef _QMI8658_IMU_H_
#define _QMI8658_IMU_H_

#include <driver/i2c_master.h>
#include <esp_log.h>
#include <cstdint>

class Qmi8658Imu {
public:
    Qmi8658Imu() = default;

    bool Init(i2c_master_bus_handle_t i2c_bus) {
        if (i2c_bus == nullptr) return false;
        const uint8_t addrs[2] = {0x6B, 0x6A};
        for (uint8_t addr : addrs) {
            if (i2c_master_probe(i2c_bus, addr, 50) != ESP_OK) {
                continue;
            }
            i2c_device_config_t cfg = {
                .dev_addr_length = I2C_ADDR_BIT_LEN_7,
                .device_address = addr,
                .scl_speed_hz = 400 * 1000,
                .scl_wait_us = 0,
                .flags = {.disable_ack_check = 0},
            };
            i2c_master_dev_handle_t dev = nullptr;
            if (i2c_master_bus_add_device(i2c_bus, &cfg, &dev) != ESP_OK || dev == nullptr) {
                continue;
            }
            uint8_t who = 0;
            if (ReadRegRaw(dev, 0x00, who) && who == 0x05) {
                dev_ = dev;
                addr_ = addr;
                // CTRL1: auto-increment (bit6), little-endian (bit5=0)
                WriteReg(0x02, 0x40);
                // CTRL2: Accel +-4g (001 << 4), 250Hz (0101) => 0x15 (8192 LSB/g)
                WriteReg(0x03, 0x15);
                // CTRL3: Gyro +-512dps (101 << 4), 250Hz (0101) => 0x55
                WriteReg(0x04, 0x55);
                // CTRL5: Low-pass filter enable for smooth readings
                WriteReg(0x06, 0x11);
                // CTRL7: Enable Accel + Gyro
                WriteReg(0x08, 0x03);
                ready_ = true;
                ESP_LOGI("QMI8658", "Initialized at I2C 0x%02X (WHO_AM_I=0x%02X)", addr_, who);
                return true;
            }
            i2c_master_bus_rm_device(dev);
        }
        ESP_LOGW("QMI8658", "IMU not detected on I2C bus");
        return false;
    }

    bool IsReady() const { return ready_; }
    uint8_t Address() const { return addr_; }

    bool ReadAccel(float& ax, float& ay, float& az) {
        if (!ready_ || dev_ == nullptr) return false;
        uint8_t reg = 0x35;  // AX_L
        uint8_t buf[6] = {0};
        if (i2c_master_transmit_receive(dev_, &reg, 1, buf, sizeof(buf), 20) != ESP_OK) {
            return false;
        }
        int16_t rx = static_cast<int16_t>((static_cast<uint16_t>(buf[1]) << 8) | buf[0]);
        int16_t ry = static_cast<int16_t>((static_cast<uint16_t>(buf[3]) << 8) | buf[2]);
        int16_t rz = static_cast<int16_t>((static_cast<uint16_t>(buf[5]) << 8) | buf[4]);
        constexpr float kScale = 1.0f / 8192.0f;  // +-4g
        ax = rx * kScale;
        ay = ry * kScale;
        az = rz * kScale;
        return true;
    }

private:
    static bool ReadRegRaw(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t& val) {
        return i2c_master_transmit_receive(dev, &reg, 1, &val, 1, 30) == ESP_OK;
    }

    bool WriteReg(uint8_t reg, uint8_t val) {
        if (dev_ == nullptr) return false;
        uint8_t buf[2] = {reg, val};
        return i2c_master_transmit(dev_, buf, sizeof(buf), 30) == ESP_OK;
    }

    i2c_master_dev_handle_t dev_ = nullptr;
    uint8_t addr_ = 0;
    bool ready_ = false;
};

#endif  // _QMI8658_IMU_H_
