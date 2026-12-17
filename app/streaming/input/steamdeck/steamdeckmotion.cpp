// SPDX-License-Identifier: GPL-3.0-or-later
#include "steamdeckmotion.h"

#include <cstdarg>
#include <cstdio>
#include <cstring>

namespace SteamDeckMotion {

namespace {

// Deck state report layout (SDL's SteamDeckStatePacket_t after the 4-byte header, packed):
// accelerometer X/Y/Z at bytes 24..29, gyroscope X/Y/Z at 30..35, little-endian int16.
const int ACCEL_OFFSET = 24;
const int GYRO_OFFSET = 30;
const int MIN_REPORT_LENGTH = 60;

// Firmware full scale: gyro +/-2000 deg/s, accelerometer +/-2 g.
const float GYRO_DPS_PER_COUNT = 2000.0f / 32768.0f;
const float ACCEL_MS2_PER_COUNT = 2.0f * 9.80665f / 32768.0f;   // SDL_STANDARD_GRAVITY

// Valve's controller protocol (SDL's controller_constants.h).
const uint8_t ID_SET_SETTINGS_VALUES = 0x87;
const uint8_t SETTING_IMU_MODE = 0x30;
const uint16_t SETTING_GYRO_MODE_SEND_RAW_ACCEL = 0x0008;
const uint16_t SETTING_GYRO_MODE_SEND_RAW_GYRO = 0x0010;

LogFunction g_Log = nullptr;

int16_t s16(const uint8_t* p)
{
    return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

uint16_t periodFor(uint16_t reportRateHz)
{
    // As the SDL pads do: keep 1 Hz representable, 0 = off, round up so millisecond
    // decimation never exceeds the requested rate.
    return reportRateHz ? (uint16_t)((1000u + reportRateHz - 1u) / reportRateHz) : 0;
}

}

bool decodeReport(const uint8_t* report, int length, Sample& out)
{
    if (report == nullptr || length < MIN_REPORT_LENGTH) return false;
    if (report[0] != 0x01 || report[1] != 0x00 || report[2] != 0x09) return false;

    const int16_t ax = s16(report + ACCEL_OFFSET), ay = s16(report + ACCEL_OFFSET + 2), az = s16(report + ACCEL_OFFSET + 4);
    const int16_t gx = s16(report + GYRO_OFFSET), gy = s16(report + GYRO_OFFSET + 2), gz = s16(report + GYRO_OFFSET + 4);

    // Same axis order and signs as SDL's Steam Deck driver (SDL_hidapi_steamdeck.c), so the
    // host sees what a raw Deck pad through SDL would send.
    out.gyro[0] = gx * GYRO_DPS_PER_COUNT;
    out.gyro[1] = gz * GYRO_DPS_PER_COUNT;
    out.gyro[2] = -gy * GYRO_DPS_PER_COUNT;
    out.accel[0] = ax * ACCEL_MS2_PER_COUNT;
    out.accel[1] = az * ACCEL_MS2_PER_COUNT;
    out.accel[2] = -ay * ACCEL_MS2_PER_COUNT;
    out.imuOff = !ax && !ay && !az && !gx && !gy && !gz;
    return true;
}

int buildImuOnReport(uint8_t* out, int capacity)
{
    if (out == nullptr || capacity < FEATURE_REPORT_SIZE) return 0;
    std::memset(out, 0, FEATURE_REPORT_SIZE);
    const uint16_t mode = SETTING_GYRO_MODE_SEND_RAW_ACCEL | SETTING_GYRO_MODE_SEND_RAW_GYRO;
    out[0] = 0x00;                    // report ID (the Deck's reports are unnumbered)
    out[1] = ID_SET_SETTINGS_VALUES;
    out[2] = 3;                       // one (setting u8, value u16 LE) triple
    out[3] = SETTING_IMU_MODE;
    out[4] = (uint8_t)(mode & 0xFF);
    out[5] = (uint8_t)(mode >> 8);
    return FEATURE_REPORT_SIZE;
}

PadKind classifyPad(uint16_t vendorId, uint16_t productId, bool hasGyro)
{
    if (hasGyro || vendorId != VENDOR_VALVE) return PadKind::Other;
    if (productId == PRODUCT_DECK) return PadKind::DeckControls;
    if (productId == PRODUCT_STEAM_VIRTUAL_GAMEPAD) return PadKind::SteamVirtualGamepad;
    return PadKind::Other;
}

void setLogFunction(LogFunction fn)
{
    g_Log = fn;
}

void logMessage(const char* format, ...)
{
    if (g_Log == nullptr) return;
    char buffer[512];
    va_list ap;
    va_start(ap, format);
    std::vsnprintf(buffer, sizeof(buffer), format, ap);
    va_end(ap);
    g_Log(buffer);
}

}

using namespace SteamDeckMotion;

SteamDeckMotionLink::SteamDeckMotionLink(MotionSink sink)
    : m_Sink(std::move(sink))
{
}

void SteamDeckMotionLink::attach(uint8_t controllerNumber)
{
    if (controllerNumber >= MAX_CONTROLLERS) return;
    std::lock_guard<std::mutex> lock(m_Mutex);
    if (m_Number >= 0 && m_Number != controllerNumber) {
        zeroGyroLocked();
    }
    m_Number = controllerNumber;
    m_GyroSent = false;
    m_HaveLastGyro = false;
    m_HaveLastAccel = false;
    m_KeepAliveSent = false;   // switch the IMU on right away if the host already wants motion
}

void SteamDeckMotionLink::detach()
{
    std::lock_guard<std::mutex> lock(m_Mutex);
    if (m_Number < 0) return;
    zeroGyroLocked();
    m_Number = -1;
}

int SteamDeckMotionLink::controllerNumber() const
{
    std::lock_guard<std::mutex> lock(m_Mutex);
    return m_Number;
}

void SteamDeckMotionLink::setRate(uint16_t controllerNumber, uint8_t motionType, uint16_t reportRateHz)
{
    if (controllerNumber >= MAX_CONTROLLERS) return;
    std::lock_guard<std::mutex> lock(m_Mutex);
    const uint16_t period = periodFor(reportRateHz);
    if (motionType == MOTION_GYRO) {
        if (!period && m_Number == controllerNumber) zeroGyroLocked();
        m_GyroPeriodMs[controllerNumber] = period;
    }
    else if (motionType == MOTION_ACCEL) {
        m_AccelPeriodMs[controllerNumber] = period;
    }
    else {
        return;
    }
    if (period && m_Number == controllerNumber) {
        m_KeepAliveSent = false;   // the host just asked: make sure the IMU is on now
    }
}

void SteamDeckMotionLink::setSuppressed(bool suppressed)
{
    std::lock_guard<std::mutex> lock(m_Mutex);
    if (suppressed && !m_Suppressed) {
        zeroGyroLocked();
    }
    m_Suppressed = suppressed;
}

void SteamDeckMotionLink::setKeepImuOn(bool keepImuOn)
{
    std::lock_guard<std::mutex> lock(m_Mutex);
    m_KeepImuOn = keepImuOn;
}

void SteamDeckMotionLink::zeroGyroLocked()
{
    if (m_Number >= 0 && m_GyroSent && m_Sink) {
        m_Sink((uint8_t)m_Number, MOTION_GYRO, 0.0f, 0.0f, 0.0f);
    }
    m_GyroSent = false;
    m_HaveLastGyro = false;
}

void SteamDeckMotionLink::handleReport(const uint8_t* report, int length, uint64_t nowMs)
{
    Sample sample;
    if (!decodeReport(report, length, sample)) return;

    std::lock_guard<std::mutex> lock(m_Mutex);
    m_Stats.reports++;
    if (sample.imuOff && !m_ImuOff) {
        // Steam has just switched the IMU off: switch it back on at the next chance instead of
        // waiting out the retry interval from the last keep-alive, which can be up to 250 ms.
        m_KeepAliveSent = false;
    }
    m_ImuOff = sample.imuOff;
    if (sample.imuOff) {
        // Steam switched the IMU off. Zeros are not "lying still" (the accelerometer would read
        // free fall), so nothing is forwarded until keepAliveDue() has switched it back on.
        m_Stats.imuOffReports++;
        return;
    }
    if (m_Number < 0 || m_Suppressed || !m_Sink) return;

    const uint8_t number = (uint8_t)m_Number;
    const uint16_t gyroPeriod = m_GyroPeriodMs[number];
    if (gyroPeriod &&
            (!m_HaveLastGyro || nowMs - m_LastGyroMs >= gyroPeriod) &&
            std::memcmp(sample.gyro, m_LastGyro, sizeof(m_LastGyro)) != 0) {
        std::memcpy(m_LastGyro, sample.gyro, sizeof(m_LastGyro));
        m_LastGyroMs = nowMs;
        m_HaveLastGyro = true;
        m_GyroSent = true;
        m_Stats.gyroSent++;
        m_Sink(number, MOTION_GYRO, sample.gyro[0], sample.gyro[1], sample.gyro[2]);
    }

    const uint16_t accelPeriod = m_AccelPeriodMs[number];
    if (accelPeriod &&
            (!m_HaveLastAccel || nowMs - m_LastAccelMs >= accelPeriod) &&
            std::memcmp(sample.accel, m_LastAccel, sizeof(m_LastAccel)) != 0) {
        std::memcpy(m_LastAccel, sample.accel, sizeof(m_LastAccel));
        m_LastAccelMs = nowMs;
        m_HaveLastAccel = true;
        m_Stats.accelSent++;
        m_Sink(number, MOTION_ACCEL, sample.accel[0], sample.accel[1], sample.accel[2]);
    }
}

bool SteamDeckMotionLink::keepAliveDue(uint64_t nowMs)
{
    std::lock_guard<std::mutex> lock(m_Mutex);
    if (!m_KeepImuOn || m_Number < 0 || (!m_GyroPeriodMs[m_Number] && !m_AccelPeriodMs[m_Number])) {
        return false;   // turned off, or nobody wants motion: leave the IMU to Steam
    }
    const uint64_t interval = m_ImuOff ? IMU_OFF_RETRY_MS : KEEP_ALIVE_MS;
    if (m_KeepAliveSent && nowMs - m_LastKeepAliveMs < interval) {
        return false;
    }
    m_KeepAliveSent = true;
    m_LastKeepAliveMs = nowMs;
    m_Stats.keepAlives++;
    return true;
}

void SteamDeckMotionLink::noteKeepAliveFailed()
{
    std::lock_guard<std::mutex> lock(m_Mutex);
    m_Stats.keepAliveFailures++;
}

SteamDeckMotionLink::Stats SteamDeckMotionLink::takeStats()
{
    std::lock_guard<std::mutex> lock(m_Mutex);
    Stats stats = m_Stats;
    m_Stats = Stats();
    return stats;
}
