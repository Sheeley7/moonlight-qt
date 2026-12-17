// SPDX-License-Identifier: GPL-3.0-or-later
// Exercises the Steam Deck motion module's SDL-free core (steamdeckmotion.h) with a virtual
// clock: the state report decoder against SDL's Steam Deck driver conventions, the "IMU on"
// feature report against Dolphin's bytes, pad matching, and the link's keep-alive, rate,
// focus and detach rules. No SDL, no device.
#include "../../app/streaming/input/steamdeck/steamdeckmotion.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

using namespace SteamDeckMotion;

static int g_Checks, g_Failed;

static void check(bool condition, const char* name)
{
    g_Checks++;
    printf("%s %s\n", condition ? "PASS" : "FAIL", name);
    if (!condition) g_Failed++;
}

static bool near(float a, float b, float eps = 0.001f) { return std::fabs(a - b) < eps; }

struct Sent { uint8_t number, type; float x, y, z; };

static void put16(uint8_t* p, int16_t v)
{
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)(((uint16_t)v) >> 8);
}

// A Deck state report as the firmware sends it: version 1.0, type 9, length 64.
static std::vector<uint8_t> deckReport(int16_t ax, int16_t ay, int16_t az, int16_t gx, int16_t gy, int16_t gz)
{
    std::vector<uint8_t> r(REPORT_SIZE, 0);
    r[0] = 0x01; r[1] = 0x00; r[2] = 0x09; r[3] = 0x40;
    put16(&r[24], ax); put16(&r[26], ay); put16(&r[28], az);
    put16(&r[30], gx); put16(&r[32], gy); put16(&r[34], gz);
    return r;
}

static void testDecoder()
{
    Sample s;
    // 16384 counts = half of full scale: 1000 deg/s and 1 g.
    std::vector<uint8_t> r = deckReport(16384, -8192, 4096, 16384, -1638, 3277);
    check(decodeReport(r.data(), (int)r.size(), s), "decoder: accepts a Deck state report");
    // SDL's driver: gyro (x, z, -y), accel (x, z, -y).
    check(near(s.gyro[0], 1000.0f), "decoder: gyro x = raw x (deg/s)");
    check(near(s.gyro[1], 3277 * 2000.0f / 32768.0f), "decoder: gyro y = raw z");
    check(near(s.gyro[2], 1638 * 2000.0f / 32768.0f), "decoder: gyro z = -raw y");
    check(near(s.accel[0], 9.80665f), "decoder: accel x = raw x (m/s^2)");
    check(near(s.accel[1], 4096 * 2.0f * 9.80665f / 32768.0f), "decoder: accel y = raw z");
    check(near(s.accel[2], 8192 * 2.0f * 9.80665f / 32768.0f), "decoder: accel z = -raw y");
    check(!s.imuOff, "decoder: moving IMU is not off");

    std::vector<uint8_t> off = deckReport(0, 0, 0, 0, 0, 0);
    check(decodeReport(off.data(), (int)off.size(), s) && s.imuOff, "decoder: all six zero = IMU off");

    std::vector<uint8_t> bad = r;
    bad[2] = 0x01;
    check(!decodeReport(bad.data(), (int)bad.size(), s), "decoder: rejects another report type");
    bad = r;
    bad[0] = 0x02;
    check(!decodeReport(bad.data(), (int)bad.size(), s), "decoder: rejects another version");
    check(!decodeReport(r.data(), 40, s), "decoder: rejects a short report");
    check(!decodeReport(nullptr, 64, s), "decoder: rejects null");
}

static void testImuOnReport()
{
    uint8_t buf[FEATURE_REPORT_SIZE];
    std::memset(buf, 0xAA, sizeof(buf));
    int n = buildImuOnReport(buf, sizeof(buf));
    // Dolphin's packet: report ID 0, ID_SET_SETTINGS_VALUES, length 3, SETTING_IMU_MODE,
    // SEND_RAW_ACCEL | SEND_RAW_GYRO (0x0018 little-endian), the rest zero.
    const uint8_t dolphin[6] = { 0x00, 0x87, 0x03, 0x30, 0x18, 0x00 };
    bool restZero = true;
    for (int i = 6; i < FEATURE_REPORT_SIZE; i++) restZero = restZero && buf[i] == 0;
    check(n == 65, "IMU on: 65 bytes");
    check(std::memcmp(buf, dolphin, 6) == 0, "IMU on: same bytes as Dolphin's Steam Deck backend");
    check(restZero, "IMU on: rest of the report is zero");
    check(buildImuOnReport(buf, 64) == 0, "IMU on: refuses a short buffer");
}

static void testClassify()
{
    check(classifyPad(0x28de, 0x1205, false) == PadKind::DeckControls, "pads: Steam's pad for the Deck (28de:1205, no sensors)");
    check(classifyPad(0x28de, 0x1205, true) == PadKind::Other, "pads: the raw Deck through SDL's driver has its own gyro");
    check(classifyPad(0x28de, 0x11ff, false) == PadKind::SteamVirtualGamepad, "pads: unidentified Steam virtual pad");
    check(classifyPad(0x054c, 0x0ce6, false) == PadKind::Other, "pads: a DualSense is not ours");
    check(classifyPad(0x28de, 0x1302, false) == PadKind::Other, "pads: a Steam Controller (2026) is not ours");
}

struct Harness {
    std::vector<Sent> sent;
    SteamDeckMotionLink link;
    Harness() : link([this](uint8_t n, uint8_t t, float x, float y, float z) { sent.push_back({n, t, x, y, z}); }) {}
    // Feeds 250 Hz reports from start to end (ms) with a slowly changing gyro.
    void feed(uint64_t start, uint64_t end, int16_t gx = 1000)
    {
        for (uint64_t t = start; t < end; t += 4) {
            // Real sensors never repeat exactly: a little noise on every axis.
            std::vector<uint8_t> r = deckReport((int16_t)(t % 13), (int16_t)(-16384 + (int)(t % 7)), 0,
                                                (int16_t)(gx + (t % 97)), 0, 0);
            link.handleReport(r.data(), (int)r.size(), t);
        }
    }
    int count(uint8_t type) const
    {
        int c = 0;
        for (const Sent& s : sent) c += s.type == type;
        return c;
    }
};

static void testLink()
{
    {
        Harness h;
        h.feed(1000, 1100);
        check(h.sent.empty(), "link: nothing before a pad is attached");
        h.link.attach(0);
        h.feed(1100, 1200);
        check(h.sent.empty(), "link: nothing until the host asks for motion");
        check(!h.link.keepAliveDue(1200), "link: IMU left alone while nobody wants motion");

        h.link.setRate(0, MOTION_GYRO, 100);
        check(h.link.keepAliveDue(1200), "link: IMU switched on as soon as the host asks");
        check(!h.link.keepAliveDue(1300), "link: not again within a second");
        check(h.link.keepAliveDue(2200), "link: again after a second");

        h.sent.clear();
        h.feed(3000, 4000);
        int gyro = h.count(MOTION_GYRO);
        check(gyro >= 80 && gyro <= 100, "link: 250 Hz decimated to at most the host's 100 Hz");
        check(h.count(MOTION_ACCEL) == 0, "link: no accelerometer until the host asks for it");
        bool allPlayer0 = true;
        for (const Sent& s : h.sent) allPlayer0 = allPlayer0 && s.number == 0;
        check(allPlayer0, "link: samples go to the attached player");

        h.link.setRate(0, MOTION_ACCEL, 50);
        h.sent.clear();
        h.feed(5000, 6000);
        int accel = h.count(MOTION_ACCEL);
        check(accel >= 40 && accel <= 50, "link: accelerometer at the host's 50 Hz");
        bool gravity = false;
        for (const Sent& s : h.sent) {
            if (s.type == MOTION_ACCEL) gravity = near(s.z, 9.80665f, 0.01f);
        }
        check(gravity, "link: Deck lying flat reads 1 g on SDL's z axis");
    }
    {
        Harness h;
        h.link.attach(0);
        h.link.setRate(0, MOTION_GYRO, 100);
        check(h.link.keepAliveDue(0), "IMU off: first keep-alive");
        std::vector<uint8_t> off = deckReport(0, 0, 0, 0, 0, 0);
        for (uint64_t t = 4; t < 400; t += 4) h.link.handleReport(off.data(), (int)off.size(), t);
        check(h.sent.empty(), "IMU off: zeros are not forwarded");
        check(h.link.keepAliveDue(300), "IMU off: switched back on after 250 ms, not a full second");
        SteamDeckMotionLink::Stats s = h.link.takeStats();
        check(s.imuOffReports == 99 && s.keepAlives == 2, "IMU off: counted in the stats");
        check(h.link.takeStats().reports == 0, "stats: reset after taking them");
    }
    {
        // Steam switches the IMU off between keep-alives: it goes back on at once, not up to
        // 250 ms later, and then at the retry interval while it stays off.
        Harness h;
        h.link.attach(0);
        h.link.setRate(0, MOTION_GYRO, 100);
        std::vector<uint8_t> on = deckReport(100, 200, 16384, 10, 20, 30);
        std::vector<uint8_t> off = deckReport(0, 0, 0, 0, 0, 0);
        h.link.handleReport(on.data(), (int)on.size(), 0);
        check(h.link.keepAliveDue(0), "IMU off again: keep-alive at the start");
        h.link.handleReport(on.data(), (int)on.size(), 96);
        check(!h.link.keepAliveDue(96), "IMU off again: nothing while it stays on");
        h.link.handleReport(off.data(), (int)off.size(), 100);
        check(h.link.keepAliveDue(100), "IMU off again: switched back on with the first report showing it off");
        h.link.handleReport(off.data(), (int)off.size(), 104);
        check(!h.link.keepAliveDue(104), "IMU off again: not re-sent on every report");
        h.link.handleReport(off.data(), (int)off.size(), 352);
        check(h.link.keepAliveDue(352), "IMU off again: retried after 250 ms while it stays off");
        h.link.handleReport(on.data(), (int)on.size(), 400);
        h.link.handleReport(off.data(), (int)off.size(), 450);
        check(h.link.keepAliveDue(450), "IMU off again: a new switch-off is answered at once too");
    }
    {
        // With the keep-alive turned off, the IMU is left to Steam (the layout's gyro binding).
        Harness h;
        h.link.setKeepImuOn(false);
        h.link.attach(0);
        h.link.setRate(0, MOTION_GYRO, 100);
        std::vector<uint8_t> on = deckReport(100, 200, 16384, 10, 20, 30);
        std::vector<uint8_t> off = deckReport(0, 0, 0, 0, 0, 0);
        check(!h.link.keepAliveDue(0), "keep-alive off: not sent when motion is wanted");
        h.link.handleReport(off.data(), (int)off.size(), 4);
        check(!h.link.keepAliveDue(4), "keep-alive off: not sent when Steam switches the IMU off");
        h.link.handleReport(on.data(), (int)on.size(), 8);
        check(!h.sent.empty(), "keep-alive off: motion still forwarded while the IMU is on");
        h.link.setKeepImuOn(true);
        check(h.link.keepAliveDue(12), "keep-alive back on: sent at once");
    }
    {
        Harness h;
        h.link.attach(0);
        h.link.setRate(0, MOTION_GYRO, 1000);
        std::vector<uint8_t> r = deckReport(0, -16384, 0, 500, 0, 0);
        for (uint64_t t = 0; t < 40; t += 4) h.link.handleReport(r.data(), (int)r.size(), t);
        check(h.sent.size() == 1, "link: identical samples are not repeated");
    }
    {
        Harness h;
        h.link.attach(0);
        h.link.setRate(0, MOTION_GYRO, 100);
        h.feed(0, 100);
        h.sent.clear();
        h.link.setSuppressed(true);
        check(h.sent.size() == 1 && h.sent[0].type == MOTION_GYRO && h.sent[0].x == 0 && h.sent[0].y == 0 && h.sent[0].z == 0,
              "focus: one zero gyro sample when input is suppressed");
        h.link.setSuppressed(true);
        h.feed(100, 300);
        check(h.sent.size() == 1, "focus: nothing while suppressed, no second zero");
        h.link.setSuppressed(false);
        h.feed(300, 400);
        check(h.count(MOTION_GYRO) > 5, "focus: motion resumes on focus");
    }
    {
        Harness h;
        h.link.attach(2);
        h.link.setRate(2, MOTION_GYRO, 100);
        h.feed(0, 100);
        h.sent.clear();
        h.link.detach();
        check(h.sent.size() == 1 && h.sent[0].number == 2 && h.sent[0].x == 0, "detach: one zero gyro sample for the old player");
        check(h.link.controllerNumber() == -1, "detach: no player");
        h.feed(100, 300);
        check(h.sent.size() == 1, "detach: nothing afterwards");
        check(!h.link.keepAliveDue(5000), "detach: IMU left to Steam");
        h.link.detach();
        check(h.sent.size() == 1, "detach: twice is harmless");
    }
    {
        Harness h;
        h.link.setRate(1, MOTION_GYRO, 50);      // the host asked before the pad was matched
        h.link.setRate(0, MOTION_GYRO, 200);     // another player's request
        h.link.attach(1);
        check(h.link.keepAliveDue(0), "rates: a request made before attaching applies");
        h.feed(0, 1000);
        int gyro = h.count(MOTION_GYRO);
        check(gyro >= 40 && gyro <= 50, "rates: the attached player's 50 Hz, not player 0's 200 Hz");
    }
    {
        Harness h;
        h.link.attach(0);
        h.link.setRate(0, MOTION_GYRO, 100);
        h.feed(0, 100);
        h.sent.clear();
        h.link.setRate(0, MOTION_GYRO, 0);
        check(h.sent.size() == 1 && h.sent[0].x == 0, "rates: gyro turned off sends one zero sample");
        h.feed(100, 300);
        check(h.sent.size() == 1, "rates: nothing after the host turns the gyro off");
        check(!h.link.keepAliveDue(10000), "rates: IMU left to Steam once the host wants no motion");
    }
    {
        Harness h;
        h.link.setRate(99, MOTION_GYRO, 100);
        h.link.attach(99);
        check(h.link.controllerNumber() == -1, "bounds: controller numbers past 15 are ignored");
    }
}

int main()
{
    testDecoder();
    testImuOnReport();
    testClassify();
    testLink();
    printf("%d checks, %d failed\n", g_Checks, g_Failed);
    return g_Failed ? 1 : 0;
}
