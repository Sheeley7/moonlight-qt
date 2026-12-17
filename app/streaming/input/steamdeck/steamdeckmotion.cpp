// SPDX-License-Identifier: GPL-3.0-or-later
#include "steamdeckmotion.h"

#include <cstdarg>
#include <cstdio>
#include <cstring>

namespace SteamDeckMotion {

namespace {

// Deck state report layout (SDL's SteamDeckStatePacket_t after the 4-byte header, packed).
const int BUTTONS_L_OFFSET = 8;
const int BUTTONS_H_OFFSET = 12;
const int LEFT_PAD_OFFSET = 16;            // X, Y
const int RIGHT_PAD_OFFSET = 20;           // X, Y
const int ACCEL_OFFSET = 24;               // X, Y, Z
const int GYRO_OFFSET = 30;                // X, Y, Z
const int LEFT_PAD_PRESSURE_OFFSET = 56;
const int RIGHT_PAD_PRESSURE_OFFSET = 58;
const int MIN_REPORT_LENGTH = 60;

// Button bits (SDL's SteamDeckButtons): ulButtonsL ...
const uint32_t L_R2 = 0x00000001;          // trigger pulled fully
const uint32_t L_L2 = 0x00000002;
const uint32_t L_L5 = 0x00008000;
const uint32_t L_R5 = 0x00010000;
const uint32_t L_LEFT_PAD_CLICK = 0x00020000;
const uint32_t L_RIGHT_PAD_CLICK = 0x00040000;
const uint32_t L_LEFT_PAD_TOUCH = 0x00080000;
const uint32_t L_RIGHT_PAD_TOUCH = 0x00100000;
// ... and ulButtonsH.
const uint32_t H_L4 = 0x00000200;
const uint32_t H_R4 = 0x00000400;
const uint32_t H_LEFT_STICK_TOUCH = 0x00004000;
const uint32_t H_RIGHT_STICK_TOUCH = 0x00008000;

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

uint16_t u16(const uint8_t* p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

uint32_t u32(const uint8_t* p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

float clamp01(float v)
{
    return v < 0.0f ? 0.0f : v > 1.0f ? 1.0f : v;
}

uint16_t periodFor(uint16_t reportRateHz)
{
    // As the SDL pads do: keep 1 Hz representable, 0 = off, round up so millisecond
    // decimation never exceeds the requested rate.
    return reportRateHz ? (uint16_t)((1000u + reportRateHz - 1u) / reportRateHz) : 0;
}

PadTouch decodePad(const uint8_t* report, bool touched, int offset, int pressureOffset)
{
    // SDL's Steam Deck driver: (0,0) top left, Y flipped from the firmware's up-positive.
    PadTouch pad;
    pad.touched = touched;
    pad.x = clamp01(s16(report + offset) / 65536.0f + 0.5f);
    pad.y = clamp01(-(float)s16(report + offset + 2) / 65536.0f + 0.5f);
    pad.pressure = clamp01(u16(report + pressureOffset) / 32768.0f);
    return pad;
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

    // The extras, as the Steam Controller (2026) driver encodes its own: grips in Xbox Elite
    // paddle order (P1 upper right, P2 upper left, P3 lower right, P4 lower left), a pad click
    // also as the touchpad button.
    const uint32_t lo = u32(report + BUTTONS_L_OFFSET);
    const uint32_t hi = u32(report + BUTTONS_H_OFFSET);
    uint32_t extras = 0;
    if (hi & H_R4) extras |= PADDLE1;
    if (hi & H_L4) extras |= PADDLE2;
    if (lo & L_R5) extras |= PADDLE3;
    if (lo & L_L5) extras |= PADDLE4;
    if (lo & L_LEFT_PAD_CLICK) extras |= LEFT_PAD_CLICK | TOUCHPAD_CLICK;
    if (lo & L_RIGHT_PAD_CLICK) extras |= RIGHT_PAD_CLICK | TOUCHPAD_CLICK;
    if (hi & H_LEFT_STICK_TOUCH) extras |= LEFT_STICK_TOUCH;
    if (hi & H_RIGHT_STICK_TOUCH) extras |= RIGHT_STICK_TOUCH;
    if (lo & L_L2) extras |= LEFT_TRIGGER_CLICK;
    if (lo & L_R2) extras |= RIGHT_TRIGGER_CLICK;
    out.extraButtons = extras;
    out.pads[0] = decodePad(report, (lo & L_LEFT_PAD_TOUCH) != 0, LEFT_PAD_OFFSET, LEFT_PAD_PRESSURE_OFFSET);
    out.pads[1] = decodePad(report, (lo & L_RIGHT_PAD_TOUCH) != 0, RIGHT_PAD_OFFSET, RIGHT_PAD_PRESSURE_OFFSET);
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

SteamDeckMotionLink::SteamDeckMotionLink(Features features, Sinks sinks)
    : m_Features(features), m_Sinks(std::move(sinks))
{
}

void SteamDeckMotionLink::attach(uint8_t controllerNumber)
{
    if (controllerNumber >= MAX_CONTROLLERS) return;
    std::lock_guard<std::mutex> lock(m_Mutex);
    if (m_Number >= 0 && m_Number != controllerNumber) {
        zeroGyroLocked();
        releaseExtrasLocked();
    }
    m_Number = controllerNumber;
    m_GyroSent = false;
    m_HaveLastGyro = false;
    m_HaveLastAccel = false;
    m_KeepAliveSent = false;   // switch the IMU on right away if the host already wants motion
    m_HavePadState = false;
    m_ExtraButtons = 0;
    m_Touched[0] = m_Touched[1] = false;
}

void SteamDeckMotionLink::detach()
{
    std::lock_guard<std::mutex> lock(m_Mutex);
    if (m_Number < 0) return;
    zeroGyroLocked();
    releaseExtrasLocked();
    m_Number = -1;
    m_HavePadState = false;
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
        releaseExtrasLocked();
    }
    m_Suppressed = suppressed;
}

void SteamDeckMotionLink::setKeepImuOn(bool keepImuOn)
{
    std::lock_guard<std::mutex> lock(m_Mutex);
    m_KeepImuOn = keepImuOn;
}

void SteamDeckMotionLink::sendPadState(int16_t controllerNumber, int16_t activeGamepadMask, int buttonFlags,
                                       uint8_t leftTrigger, uint8_t rightTrigger, int16_t leftStickX,
                                       int16_t leftStickY, int16_t rightStickX, int16_t rightStickY)
{
    std::lock_guard<std::mutex> lock(m_Mutex);
    m_Mask = activeGamepadMask;
    if (m_Features.extras && controllerNumber == m_Number) {
        m_PadState.buttons = buttonFlags;
        m_PadState.lt = leftTrigger;
        m_PadState.rt = rightTrigger;
        m_PadState.lsX = leftStickX;
        m_PadState.lsY = leftStickY;
        m_PadState.rsX = rightStickX;
        m_PadState.rsY = rightStickY;
        m_HavePadState = true;
        buttonFlags |= (int)m_ExtraButtons;
    }
    if (m_Sinks.state) {
        m_Sinks.state(controllerNumber, activeGamepadMask, buttonFlags, leftTrigger, rightTrigger,
                      leftStickX, leftStickY, rightStickX, rightStickY);
    }
}

void SteamDeckMotionLink::setGamepadMask(int16_t activeGamepadMask)
{
    std::lock_guard<std::mutex> lock(m_Mutex);
    m_Mask = activeGamepadMask;
}

void SteamDeckMotionLink::zeroGyroLocked()
{
    if (m_Number >= 0 && m_GyroSent && m_Sinks.motion) {
        m_Sinks.motion((uint8_t)m_Number, MOTION_GYRO, 0.0f, 0.0f, 0.0f);
    }
    m_GyroSent = false;
    m_HaveLastGyro = false;
}

void SteamDeckMotionLink::releaseExtrasLocked()
{
    if (m_Number < 0) return;
    for (int pad = 0; pad < 2; pad++) {
        if (m_Touched[pad]) {
            PadTouch lifted = {};
            updatePadLocked(pad, lifted);
        }
    }
    setExtraButtonsLocked(0);
}

void SteamDeckMotionLink::setExtraButtonsLocked(uint32_t extras)
{
    if (extras == m_ExtraButtons) return;
    m_ExtraButtons = extras;
    m_Stats.buttonChanges++;
    sendStateLocked();
}

void SteamDeckMotionLink::sendStateLocked()
{
    // Before Moonlight has sent the pad's first state there is nothing to add the extras to;
    // they go out with that first state.
    if (m_Number < 0 || !m_HavePadState || !m_Sinks.state) return;
    m_Sinks.state((int16_t)m_Number, m_Mask, m_PadState.buttons | (int)m_ExtraButtons, m_PadState.lt, m_PadState.rt,
                  m_PadState.lsX, m_PadState.lsY, m_PadState.rsX, m_PadState.rsY);
}

void SteamDeckMotionLink::updatePadLocked(int pad, const PadTouch& touch)
{
    // As the Steam Controller (2026) driver's default "split pads": both pads on touchpad 0,
    // the left pad as finger 0 in the left half, the right pad as finger 1 in the right half.
    // A Vibepollo host emulating a Steam Controller splits them back into two pads.
    if (!m_Sinks.touch) return;
    const uint8_t number = (uint8_t)m_Number;
    if (touch.touched) {
        const float x = pad == 0 ? touch.x * 0.5f : 0.5f + touch.x * 0.5f;
        const float now[3] = { x, touch.y, touch.pressure };
        if (m_Touched[pad] && std::memcmp(now, m_LastTouch[pad], sizeof(now)) == 0) {
            return;   // a resting finger: the firmware repeats the same position at 250 Hz
        }
        std::memcpy(m_LastTouch[pad], now, sizeof(now));
        m_Sinks.touch(number, m_Touched[pad] ? TOUCH_MOVE : TOUCH_DOWN, 0, (uint32_t)pad, x, touch.y, touch.pressure);
        m_Touched[pad] = true;
        m_Stats.touchEvents++;
    }
    else if (m_Touched[pad]) {
        m_Sinks.touch(number, TOUCH_UP, 0, (uint32_t)pad, 0.0f, 0.0f, 0.0f);
        m_Touched[pad] = false;
        m_Stats.touchEvents++;
    }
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
        m_Stats.imuOffReports++;
    }
    if (m_Number < 0 || m_Suppressed) return;

    if (m_Features.extras) {
        // Buttons and pads are valid whether or not Steam has the IMU switched on.
        setExtraButtonsLocked(sample.extraButtons);
        updatePadLocked(0, sample.pads[0]);
        updatePadLocked(1, sample.pads[1]);
    }

    // With the IMU off, zeros are not "lying still" (the accelerometer would read free fall), so
    // no motion is forwarded until keepAliveDue() has switched it back on.
    if (!m_Features.motion || sample.imuOff || !m_Sinks.motion) return;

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
        m_Sinks.motion(number, MOTION_GYRO, sample.gyro[0], sample.gyro[1], sample.gyro[2]);
    }

    const uint16_t accelPeriod = m_AccelPeriodMs[number];
    if (accelPeriod &&
            (!m_HaveLastAccel || nowMs - m_LastAccelMs >= accelPeriod) &&
            std::memcmp(sample.accel, m_LastAccel, sizeof(m_LastAccel)) != 0) {
        std::memcpy(m_LastAccel, sample.accel, sizeof(m_LastAccel));
        m_LastAccelMs = nowMs;
        m_HaveLastAccel = true;
        m_Stats.accelSent++;
        m_Sinks.motion(number, MOTION_ACCEL, sample.accel[0], sample.accel[1], sample.accel[2]);
    }
}

bool SteamDeckMotionLink::keepAliveDue(uint64_t nowMs)
{
    std::lock_guard<std::mutex> lock(m_Mutex);
    if (!m_Features.motion || !m_KeepImuOn || m_Number < 0 ||
            (!m_GyroPeriodMs[m_Number] && !m_AccelPeriodMs[m_Number])) {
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
