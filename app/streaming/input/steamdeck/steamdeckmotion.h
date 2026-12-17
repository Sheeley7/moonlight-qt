// SPDX-License-Identifier: GPL-3.0-or-later
// Steam Deck built-in gyro and accelerometer for Steam's virtual gamepad.
//
// In Game Mode, Steam hands Moonlight a virtual gamepad for the Deck's built-in controls. It
// carries the buttons, sticks and triggers exactly as the Steam Input layout maps them, but no
// motion sensors. This module reads only the IMU from the Deck's real controller (USB
// 28de:1205, HID interface 2, the hidraw node Steam itself reads) and attaches it to that
// virtual pad, so the host gets one controller: Steam Input's buttons plus the Deck's gyro.
//
// Steam switches the IMU off when the active layout does not use the gyro and again whenever
// its overlay closes, so while the host wants motion the module re-sends the firmware's
// "IMU on" setting (SETTING_IMU_MODE = SEND_RAW_ACCEL | SEND_RAW_GYRO) once a second, and
// within a quarter second after reports show it off. Dolphin's Steam Deck backend and
// SteamDeckGyroDSU do the same. Nothing else about the controller is touched.
//
// This file is SDL-free so the decoder, pad matching, keep-alive and rate logic can be tested
// with a virtual clock (tests/steamdeckmotion). steamdecksdl.h owns the device and the thread.
#pragma once

#include <cstdint>
#include <functional>
#include <mutex>

namespace SteamDeckMotion {

constexpr uint16_t VENDOR_VALVE = 0x28DE;
constexpr uint16_t PRODUCT_DECK = 0x1205;                    // built-in controls, LCD and OLED
constexpr uint16_t PRODUCT_STEAM_VIRTUAL_GAMEPAD = 0x11FF;   // when SDL has no virtual pad info
constexpr int DECK_INTERFACE = 2;                            // the vendor interface with state reports
constexpr uint16_t VENDOR_USAGE_PAGE = 0xFF00;

constexpr int REPORT_SIZE = 64;
constexpr int FEATURE_REPORT_SIZE = 65;   // report ID 0 + 64 bytes, as SDL and Dolphin send it

constexpr uint64_t KEEP_ALIVE_MS = 1000;      // re-send "IMU on" this often while motion is wanted
constexpr uint64_t IMU_OFF_RETRY_MS = 250;    // sooner when the reports say it is off
constexpr int MAX_CONTROLLERS = 16;

// Moonlight's LI_MOTION_TYPE_* values, kept here so this file needs no Limelight.h.
constexpr uint8_t MOTION_ACCEL = 0x01;
constexpr uint8_t MOTION_GYRO = 0x02;

struct Sample {
    float gyro[3];    // deg/s, in SDL's gamepad axes (what Moonlight sends for every pad)
    float accel[3];   // m/s^2, in SDL's gamepad axes
    bool imuOff;      // all six raw values are zero: the IMU is switched off
};

// Decodes a Deck state report (version 1.0, type 9). Returns false for anything else.
bool decodeReport(const uint8_t* report, int length, Sample& out);

// Writes the "IMU on" feature report (report ID first) and returns its length, or 0 when
// capacity is too small.
int buildImuOnReport(uint8_t* out, int capacity);

enum class PadKind {
    Other,                 // not ours: the pad has its own motion, or is not Steam's Deck pad
    DeckControls,          // Steam's virtual pad, identified by SDL as the Deck's controls
    SteamVirtualGamepad,   // a Steam virtual pad SDL could not identify (no virtual pad info)
};

// What an SDL gamepad is, from the VID/PID SDL reports and whether SDL gives it a gyro. SDL3
// reports the real device's VID/PID for Steam's virtual pads when it can read Steam's virtual
// gamepad info (the Flatpak mounts it), so Steam's pad for the Deck reads as 28de:1205 with no
// sensors, while the raw controller through SDL's own Deck driver reads 28de:1205 with them.
PadKind classifyPad(uint16_t vendorId, uint16_t productId, bool hasGyro);

using LogFunction = void (*)(const char* message);
void setLogFunction(LogFunction fn);
void logMessage(const char* format, ...)
#if defined(__GNUC__)
    __attribute__((format(printf, 1, 2)))
#endif
    ;

}

// The state shared by the main thread (which pad, what the host asked for, window focus) and
// the reader thread (reports in, motion out, when to re-send "IMU on"). All methods are
// thread-safe; the sink is called with the link's mutex held, so once detach() returns
// nothing more is sent for the old pad.
class SteamDeckMotionLink {
public:
    using MotionSink = std::function<void(uint8_t controllerNumber, uint8_t motionType, float x, float y, float z)>;

    struct Stats {
        unsigned long reports = 0;
        unsigned long imuOffReports = 0;
        unsigned long gyroSent = 0;
        unsigned long accelSent = 0;
        unsigned long keepAlives = 0;
        unsigned long keepAliveFailures = 0;
    };

    explicit SteamDeckMotionLink(MotionSink sink);

    // ----- main thread -----
    // The pad announced as this controller number now carries the Deck's motion.
    void attach(uint8_t controllerNumber);
    // Stops sending; a gyro that was moving gets one zero sample so the aim does not drift on.
    void detach();
    int controllerNumber() const;   // -1 when detached
    // The host's ConnListenerSetMotionEventState, remembered per controller number so a pad
    // attached after the request still honours it. 0 Hz turns that sensor off.
    void setRate(uint16_t controllerNumber, uint8_t motionType, uint16_t reportRateHz);
    // Window focus with background gamepad input off: drop motion, zero a moving gyro once.
    void setSuppressed(bool suppressed);
    // Whether keepAliveDue() switches the IMU back on (default) or leaves it entirely to Steam,
    // for a Steam Input layout with an always-on gyro binding.
    void setKeepImuOn(bool keepImuOn);

    // ----- reader thread -----
    void handleReport(const uint8_t* report, int length, uint64_t nowMs);
    // True when the "IMU on" report should be sent now; the call counts as the send.
    bool keepAliveDue(uint64_t nowMs);
    void noteKeepAliveFailed();
    // Counters since the last call (for the periodic log line).
    Stats takeStats();

private:
    void zeroGyroLocked();

    MotionSink m_Sink;
    mutable std::mutex m_Mutex;
    int m_Number = -1;
    bool m_Suppressed = false;
    uint16_t m_GyroPeriodMs[SteamDeckMotion::MAX_CONTROLLERS] = {};
    uint16_t m_AccelPeriodMs[SteamDeckMotion::MAX_CONTROLLERS] = {};

    bool m_GyroSent = false;            // a gyro sample went out under this attachment
    bool m_HaveLastGyro = false;
    bool m_HaveLastAccel = false;
    uint64_t m_LastGyroMs = 0;
    uint64_t m_LastAccelMs = 0;
    float m_LastGyro[3] = {};
    float m_LastAccel[3] = {};

    bool m_ImuOff = false;              // the newest report had the IMU switched off
    bool m_KeepImuOn = true;
    bool m_KeepAliveSent = false;
    uint64_t m_LastKeepAliveMs = 0;

    Stats m_Stats;
};
