/**
 * @file    12_StdBanks.ino
 * @brief   Example 12 — master-timed periods on the STD snapshot banks.
 *          Two periods of different length run side by side, each on its own
 *          bank: per period the sketch latches the bank, reads the snapshot
 *          and converts it to average power and Wh with its own measured dt.
 *
 * Needs an STD module that reports snapshot banks (capability bit 8). The
 * library keeps its own period on bank 0 (or on the module's counters), so
 * banks 2 and 3 are free for the application. On a module without banks the
 * sketch says so and stops.
 *
 * Wiring (ESP32 example):
 *   rbAmp SDA -> GPIO21   (override: -DRBAMP_SDA=25)
 *   rbAmp SCL -> GPIO22   (override: -DRBAMP_SCL=26)
 *   rbAmp GND -> GND
 *   rbAmp VCC -> per the module's label
 *
 * Expected output (STD module, 1 channel, ~1.2 kW load):
 *   line=STD channels=1 banks armed: 0,2,3
 *   bank 2: dt=10.0s P_avg=1200.0W import=3.3333Wh export=0.0000Wh
 *   bank 2: dt=10.0s P_avg=1200.0W import=3.3333Wh export=0.0000Wh
 *   ...
 *   bank 3: dt=60.0s P_avg=1200.0W import=20.0000Wh export=0.0000Wh
 */
#include <Wire.h>
#include <RbAmp.h>

#ifndef RBAMP_SDA
#define RBAMP_SDA 21
#endif
#ifndef RBAMP_SCL
#define RBAMP_SCL 22
#endif

static RbAmp dev(Wire, 0x50);

struct Period {
    uint8_t  bank;
    uint32_t length_ms;     /* how often this period is closed */
    uint32_t anchor_ms;     /* master time of the previous latch request of this bank */
};
static Period periods[] = {
    { 2, 10000UL, 0 },
    { 3, 60000UL, 0 },
};
static const uint8_t kPeriods = sizeof periods / sizeof periods[0];

/* Latch a bank, give the module one measurement window boundary to take the
 * snapshot, read it and report the period that just ended. */
static void closePeriod(Period& p) {
    const uint32_t t_req = millis();
    const uint32_t dt    = t_req - p.anchor_ms;
    if (!dev.stdLatch(p.bank)) {
        Serial.print(F("bank ")); Serial.print(p.bank);
        Serial.print(F(": latch failed: ")); Serial.println(dev.errorString());
        return;
    }
    delay(300);   /* the latch lands at the next window boundary: safe upper bound (window 100 ms from image 0x7C, up to ~260 ms before) */

    RbAmpStdLatch L;
    if (!dev.stdReadLatch(p.bank, L)) {
        /* RB_ERR_STALE: the module lost the bank's arm (a reset) and the
         * library re-armed it. This period carries no data: drop it and start
         * the next one from this request. */
        Serial.print(F("bank ")); Serial.print(p.bank);
        Serial.print(F(": period dropped: ")); Serial.println(dev.errorString());
        p.anchor_ms = t_req;
        return;
    }
    if (L.win_count > 0) {
        double wh_in = 0, wh_out = 0;
        RbAmp::stdLatchWh(L, dt, RBAMP_STD_TOTAL, wh_in, wh_out);
        Serial.print(F("bank ")); Serial.print(p.bank);
        Serial.print(F(": dt=")); Serial.print(dt / 1000.0, 1);
        Serial.print(F("s P_avg=")); Serial.print(L.p_avg, 1);
        Serial.print(F("W import=")); Serial.print(wh_in, 4);
        Serial.print(F("Wh export=")); Serial.print(wh_out, 4); Serial.println(F("Wh"));
    }
    p.anchor_ms = t_req;
}

void setup() {
    Serial.begin(115200);
    while (!Serial && millis() < 3000) { }
    Serial.println();
    Serial.println(F("rbAmp — Example 12: StdBanks (master-timed periods on snapshot banks)"));

#if defined(ARDUINO_ARCH_ESP32)
    Wire.begin(RBAMP_SDA, RBAMP_SCL);
#else
    Wire.begin();
#endif
    dev.setLogStream(&Serial);

    while (!dev.begin()) {
        Serial.print(F("begin() failed: "));
        Serial.println(dev.errorString());
        delay(1000);
    }
    if (dev.line() != RbAmpLine::Std) {
        Serial.println(F("This example needs an STD module (line=BASIC found)."));
        while (true) delay(1000);
    }

    /* Arm bank 0 (the library's own period), plus ours. The arm mask lives in
     * module RAM: a module reset clears it, the library re-arms a bank when it
     * reads an empty snapshot. */
    uint8_t mask = 0x01;
    for (uint8_t i = 0; i < kPeriods; ++i) mask |= static_cast<uint8_t>(1u << periods[i].bank);
    if (!dev.stdArmBanks(mask)) {
        Serial.print(F("No snapshot banks on this module: "));
        Serial.println(dev.errorString());
        while (true) delay(1000);
    }
    Serial.print(F("line=STD channels=")); Serial.print(dev.channels());
    Serial.print(F(" banks armed:"));
    bool first = true;
    for (uint8_t b = 0; b < 8; ++b) {
        if (mask & (1u << b)) { Serial.print(first ? F(" ") : F(",")); Serial.print(b); first = false; }
    }
    Serial.println();

    /* The first latch of a bank starts its period; nothing to report yet.
     * Take the master time BEFORE the request: the module snapshots at the
     * moment it takes the command, and the call returns later. */
    for (uint8_t i = 0; i < kPeriods; ++i) {
        const uint32_t t_req = millis();
        if (dev.stdLatch(periods[i].bank)) periods[i].anchor_ms = t_req;
    }
}

void loop() {
    for (uint8_t i = 0; i < kPeriods; ++i) {
        if (millis() - periods[i].anchor_ms >= periods[i].length_ms) closePeriod(periods[i]);
    }
    delay(100);
}
