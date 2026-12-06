// SPDX-License-Identifier: BSD-2-Clause-Patent
// Battery fuel gauge & charger monitor for Xiaomi 10 Ultra (cas, SM8250):
//   - Boot arg cas-bat=1: read-only I2C diagnostic polling only (logs raw registers, does not publish IOPMPowerSource)
//   - Boot arg cas-bat=2: read-only I2C polling + publish CasBattery (IOPMPowerSource) to iPadOS powerd
//
// Hardware (verified from cas live-fdt.dts + mainline Linux pinctrl-sm8250.c / bq27xxx_battery.c / TI BQ25790 datasheet):
//   - Bus: qupv3_se15_i2c (i2c@884000), TLMM SOUTH (0x0f500000) GPIO 44 (SDA) and GPIO 45 (SCL)
//   - Fuel gauge: TI BQ28Z610 at 7-bit I2C 0x55 (2S smart battery gauge, 16-bit LE standard commands)
//   - Charger:    TI BQ25790  at 7-bit I2C 0x6B (2S buck-boost charger, 8-bit status + 16-bit BE ADC)
//
// Safety: strictly read-only on I2C (never writes to any battery/charger register), open-drain GPIO bit-banging
// (output latch always 0, never drives the bus high), restores GPIO 44/45 pin mux after every poll, and only
// publishes IOPMPowerSource once BQ28Z610 returns a sanity-checked reading (never publishes a bogus 0% / critical).
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOWorkLoop.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/pwr_mgt/IOPM.h>
#include <IOKit/pwr_mgt/IOPMPowerSource.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSMetaClass.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSSymbol.h>
#include <pexpert/pexpert.h>
#include <stdarg.h>
#include <string.h>

extern "C" void cas_wifi_logf(int level, const char *format, ...) __attribute__((weak_import));

namespace {

constexpr uint64_t kTlmmSouth = 0x0f500000ULL;
constexpr unsigned kPinSda = 44u, kPinScl = 45u;
constexpr uint32_t kFuncMask = 0x3cu, kPullMask = 0x3u, kDriveMask = 0x1c0u;
constexpr uint32_t kOe = 1u << 9, kOut = 1u << 1, kIn = 1u << 0;
constexpr unsigned kI2cHalfUs = 10u; // ~50 kHz gentle SMBus/I2C clock

constexpr uint8_t kAddrBq28z610 = 0x55u;
constexpr uint8_t kAddrBq25790  = 0x6bu;

// TI BQ28Z610 standard data commands (16-bit little-endian, mainline bq27xxx_battery.c bq28z610_regs)
constexpr uint8_t kFgTemp   = 0x06u; // 0.1 K unsigned
constexpr uint8_t kFgVolt   = 0x08u; // mV unsigned (2S pack)
constexpr uint8_t kFgFlags  = 0x0au; // BatteryStatus: bit 6 DSG, bit 5 FC, bit 4 FD (BQ27Z561_O_BITS)
constexpr uint8_t kFgCurr   = 0x0cu; // mA signed (instantaneous; + charging, - discharging)
constexpr uint8_t kFgRemCap = 0x10u; // mAh unsigned
constexpr uint8_t kFgFcc    = 0x12u; // mAh unsigned
constexpr uint8_t kFgAvgCur = 0x14u; // mA signed (average)
constexpr uint8_t kFgTte    = 0x16u; // minutes unsigned (0xffff = unknown)
constexpr uint8_t kFgTtf    = 0x18u; // minutes unsigned (0xffff = unknown)
constexpr uint8_t kFgCycles = 0x2au; // cycle count unsigned
constexpr uint8_t kFgSoc    = 0x2cu; // relative state of charge (0..100 %)
constexpr uint8_t kFgDesign = 0x3cu; // design capacity mAh unsigned

constexpr uint16_t kFgFlagFd  = 1u << 4;
constexpr uint16_t kFgFlagFc  = 1u << 5;
constexpr uint16_t kFgFlagDsg = 1u << 6;

// TI BQ25790 read-only status & ADC registers
constexpr uint8_t kChgStat0   = 0x1bu; // bit0 VBUS_PRESENT, bit1 AC1, bit2 AC2, bit3 PG_STAT
constexpr uint8_t kChgStat1   = 0x1cu; // bits 7:5 CHG_STAT, bits 4:1 VBUS_STAT
constexpr uint8_t kChgAdcCtrl = 0x2eu; // bit 7 ADC_EN (read-only inspection)
constexpr uint8_t kChgIbusAdc = 0x31u; // 16-bit BE signed mA
constexpr uint8_t kChgVbusAdc = 0x35u; // 16-bit BE unsigned mV
constexpr uint8_t kChgPartInf = 0x48u; // PART_INFO (0x01 for BQ25790)

constexpr uint32_t kInitialPollMs = 1000u;
constexpr uint32_t kPollMs = 5000u;

__attribute__((format(printf, 1, 2))) void say(const char *fmt, ...) {
    char line[160];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(line, sizeof line, fmt, ap);
    va_end(ap);
    IOLog("cas-bat: %s\n", line);
    if (cas_wifi_logf) cas_wifi_logf(8, "bat: %s", line);
}

struct Pin {
    IOMemoryMap *map;
    volatile uint32_t *ctl;
    volatile uint32_t *io;
    uint32_t savedCtl, savedOut;
};

struct I2cBus {
    Pin sda, scl;
    bool mapped;
};

bool mapPin(Pin &p, uint64_t addr) {
    IODeviceMemory *mem = IODeviceMemory::withRange(addr, 0x1000);
    p.map = mem ? mem->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (mem) mem->release();
    if (!p.map) return false;
    volatile uint8_t *va = reinterpret_cast<volatile uint8_t *>(p.map->getVirtualAddress());
    p.ctl = reinterpret_cast<volatile uint32_t *>(va);
    p.io = reinterpret_cast<volatile uint32_t *>(va + 4);
    return true;
}

void pinRel(Pin &p) { *p.ctl &= ~kOe; __asm__ volatile("dsb sy" ::: "memory"); }
void pinLow(Pin &p) { *p.ctl |= kOe; __asm__ volatile("dsb sy" ::: "memory"); }
bool pinIn(const Pin &p) { return (*p.io & kIn) != 0; }

bool busAcquire(I2cBus &b) {
    if (!b.mapped) return false;
    Pin *pins[2] = {&b.sda, &b.scl};
    for (unsigned i = 0; i < 2; ++i) {
        pins[i]->savedCtl = *pins[i]->ctl;
        pins[i]->savedOut = *pins[i]->io & kOut;
        *pins[i]->io &= ~kOut; // latch 0 before switching to GPIO input (open-drain)
        *pins[i]->ctl = pins[i]->savedCtl & ~(kFuncMask | kOe | kPullMask | kDriveMask);
    }
    __asm__ volatile("dsb sy" ::: "memory");
    IODelay(20);
    return pinIn(b.sda) && pinIn(b.scl);
}

void busRelease(I2cBus &b) {
    if (!b.mapped) return;
    Pin *pins[2] = {&b.sda, &b.scl};
    for (unsigned i = 0; i < 2; ++i) {
        *pins[i]->ctl &= ~kOe;
        *pins[i]->io = (*pins[i]->io & ~kOut) | pins[i]->savedOut;
        *pins[i]->ctl = pins[i]->savedCtl;
    }
    __asm__ volatile("dsb sy" ::: "memory");
}

bool sclHigh(I2cBus &b) {
    pinRel(b.scl);
    // Tolerate up to 10 ms clock stretching (BQ28Z610 MCU stretches SCL while preparing replies).
    for (unsigned i = 0; i < 1000u; ++i) {
        if (pinIn(b.scl)) return true;
        IODelay(10);
    }
    return false;
}

void i2cStart(I2cBus &b) {
    pinRel(b.sda);
    sclHigh(b);
    IODelay(kI2cHalfUs);
    pinLow(b.sda);
    IODelay(kI2cHalfUs);
    pinLow(b.scl);
    IODelay(kI2cHalfUs);
}

void i2cStop(I2cBus &b) {
    pinLow(b.sda);
    IODelay(kI2cHalfUs);
    sclHigh(b);
    IODelay(kI2cHalfUs);
    pinRel(b.sda);
    IODelay(100); // BQ28Z610 TRM requires t_BUF >= 66 us bus-free time between commands
}

bool i2cWrByte(I2cBus &b, uint8_t v) {
    for (int bit = 7; bit >= 0; --bit) {
        if ((v >> bit) & 1u) pinRel(b.sda); else pinLow(b.sda);
        IODelay(kI2cHalfUs);
        if (!sclHigh(b)) return false;
        IODelay(kI2cHalfUs);
        pinLow(b.scl);
    }
    pinRel(b.sda);
    IODelay(kI2cHalfUs);
    if (!sclHigh(b)) return false;
    IODelay(kI2cHalfUs / 2u);
    const bool ack = !pinIn(b.sda);
    IODelay(kI2cHalfUs / 2u);
    pinLow(b.scl);
    IODelay(kI2cHalfUs);
    return ack;
}

bool i2cRdByte(I2cBus &b, bool last, uint8_t &out) {
    uint8_t v = 0;
    pinRel(b.sda);
    for (int bit = 7; bit >= 0; --bit) {
        IODelay(kI2cHalfUs);
        if (!sclHigh(b)) return false;
        IODelay(kI2cHalfUs / 2u);
        v = (uint8_t)((v << 1) | (pinIn(b.sda) ? 1u : 0u));
        IODelay(kI2cHalfUs / 2u);
        pinLow(b.scl);
    }
    if (!last) pinLow(b.sda);
    IODelay(kI2cHalfUs);
    if (!sclHigh(b)) return false;
    IODelay(kI2cHalfUs);
    pinLow(b.scl);
    pinRel(b.sda);
    IODelay(kI2cHalfUs);
    out = v;
    return true;
}

bool i2cReadBytes(I2cBus &b, uint8_t addr, uint8_t reg, uint8_t *dst, unsigned count) {
    bool ok = true;
    i2cStart(b);
    if (!i2cWrByte(b, (uint8_t)(addr << 1))) ok = false;
    if (ok && !i2cWrByte(b, reg)) ok = false;
    if (ok) {
        i2cStart(b);
        if (!i2cWrByte(b, (uint8_t)((addr << 1) | 1u))) ok = false;
    }
    for (unsigned i = 0; ok && i < count; ++i) {
        if (!i2cRdByte(b, i + 1u == count, dst[i])) ok = false;
    }
    i2cStop(b);
    return ok;
}

bool i2cReadU8(I2cBus &b, uint8_t addr, uint8_t reg, uint8_t &val) {
    return i2cReadBytes(b, addr, reg, &val, 1u);
}

bool i2cReadU16Le(I2cBus &b, uint8_t addr, uint8_t reg, uint16_t &val) {
    uint8_t raw[2] = {};
    if (!i2cReadBytes(b, addr, reg, raw, 2u)) return false;
    val = (uint16_t)((uint16_t)raw[0] | ((uint16_t)raw[1] << 8));
    return true;
}

bool i2cReadU16Be(I2cBus &b, uint8_t addr, uint8_t reg, uint16_t &val) {
    uint8_t raw[2] = {};
    if (!i2cReadBytes(b, addr, reg, raw, 2u)) return false;
    val = (uint16_t)(((uint16_t)raw[0] << 8) | (uint16_t)raw[1]);
    return true;
}

struct BatReading {
    bool fgOk, chgOk;
    uint16_t soc, voltMv, flags, remMah, fccMah, designMah, cycles, tteMin, ttfMin, tempRaw;
    int16_t currMa, avgCurrMa;
    uint8_t partInfo, stat0, stat1, adcCtrl;
    uint16_t vbusMv;
    int16_t ibusMa;
    // Derived iPadOS state
    bool sane, external, charging, fullyCharged, tempValid;
    int32_t tempC100; // hundredths of deg C
    uint32_t adapterFamily;
    int32_t adapterMv, adapterMa, adapterWatts;
};

uint32_t vbusStatToFamily(uint8_t vbusStat) {
    switch (vbusStat) {
    case 1: return 0xe0004000u; // USB Host SDP
    case 2: return 0xe0004005u; // USB CDP
    case 3: return 0xe0004004u; // USB DCP
    case 4:                     // HVDCP
    case 11: return 0xe000400au; // PD
    default: return 0xe0004007u; // Unknown USB adapter
    }
}

bool pollHardware(I2cBus &b, BatReading &r) {
    memset(&r, 0, sizeof r);
    if (!busAcquire(b)) {
        const uint32_t sdaCtl = *b.sda.ctl, sclCtl = *b.scl.ctl;
        const uint32_t sdaIn = pinIn(b.sda), sclIn = pinIn(b.scl);
        busRelease(b);
        say("i2c bus stuck low (sda=%u scl=%u ctl=%x/%x)", sdaIn, sclIn, sdaCtl, sclCtl);
        return false;
    }

    // 1. Read TI BQ28Z610 (0x55) fuel gauge
    uint16_t currRaw = 0, avgRaw = 0;
    bool ok = i2cReadU16Le(b, kAddrBq28z610, kFgSoc, r.soc) &&
              i2cReadU16Le(b, kAddrBq28z610, kFgVolt, r.voltMv) &&
              i2cReadU16Le(b, kAddrBq28z610, kFgFlags, r.flags) &&
              i2cReadU16Le(b, kAddrBq28z610, kFgCurr, currRaw);
    if (ok) {
        r.fgOk = true;
        r.currMa = (int16_t)currRaw;
        if (i2cReadU16Le(b, kAddrBq28z610, kFgAvgCur, avgRaw)) r.avgCurrMa = (int16_t)avgRaw;
        else r.avgCurrMa = r.currMa;
        (void)i2cReadU16Le(b, kAddrBq28z610, kFgTemp, r.tempRaw);
        (void)i2cReadU16Le(b, kAddrBq28z610, kFgRemCap, r.remMah);
        (void)i2cReadU16Le(b, kAddrBq28z610, kFgFcc, r.fccMah);
        (void)i2cReadU16Le(b, kAddrBq28z610, kFgDesign, r.designMah);
        (void)i2cReadU16Le(b, kAddrBq28z610, kFgCycles, r.cycles);
        (void)i2cReadU16Le(b, kAddrBq28z610, kFgTte, r.tteMin);
        (void)i2cReadU16Le(b, kAddrBq28z610, kFgTtf, r.ttfMin);
    }

    // 2. Read TI BQ25790 (0x6B) charger status (100% read-only)
    if (i2cReadU8(b, kAddrBq25790, kChgPartInf, r.partInfo) &&
        i2cReadU8(b, kAddrBq25790, kChgStat0, r.stat0) &&
        i2cReadU8(b, kAddrBq25790, kChgStat1, r.stat1)) {
        r.chgOk = true;
        (void)i2cReadU8(b, kAddrBq25790, kChgAdcCtrl, r.adcCtrl);
        uint16_t ibusRaw = 0;
        if (i2cReadU16Be(b, kAddrBq25790, kChgVbusAdc, r.vbusMv) &&
            i2cReadU16Be(b, kAddrBq25790, kChgIbusAdc, ibusRaw)) {
            r.ibusMa = (int16_t)ibusRaw;
        }
    }

    busRelease(b);

    // One-time read-only address probe if neither 0x55 nor 0x6B answered (diagnostic only)
    static bool scanned;
    if (!r.fgOk && !r.chgOk && !scanned) {
        scanned = true;
        if (busAcquire(b)) {
            char found[96] = {};
            unsigned pos = 0;
            for (uint8_t a = 0x08u; a <= 0x77u; ++a) {
                i2cStart(b);
                const bool ack = i2cWrByte(b, (uint8_t)((a << 1) | 1u));
                if (ack) {
                    uint8_t dummy = 0;
                    (void)i2cRdByte(b, true, dummy);
                }
                i2cStop(b);
                if (ack && pos + 5u < sizeof found) {
                    pos += (unsigned)snprintf(found + pos, sizeof found - pos, "%s%02x", pos ? " " : "", a);
                }
            }
            busRelease(b);
            say("se15 scan: [%s]", found[0] ? found : "none");
        }
    }

    // Sanity check before exposing to iPadOS powerd
    r.sane = r.fgOk && r.soc <= 100u && r.voltMv >= 3000u && r.voltMv <= 10000u;
    if (r.fgOk && r.tempRaw >= 2331u && r.tempRaw <= 3631u) {
        r.tempValid = true;
        r.tempC100 = ((int32_t)r.tempRaw - 2731) * 10;
    }

    const uint8_t chgStat = (uint8_t)((r.stat1 >> 5) & 0x7u);
    const uint8_t vbusStat = (uint8_t)((r.stat1 >> 1) & 0xfu);
    const bool vbusPresent = r.chgOk && ((r.stat0 & 0x0fu) != 0u) && vbusStat != 7u; // exclude OTG
    const bool fgDsg = (r.flags & kFgFlagDsg) != 0u;
    const bool fgFc  = (r.flags & kFgFlagFc) != 0u;
    const int32_t cur = r.currMa != 0 ? r.currMa : r.avgCurrMa;

    r.external = r.chgOk ? (vbusPresent || cur > 50) : (!fgDsg || cur > 50);
    r.charging = r.external && ((r.chgOk && chgStat >= 1u && chgStat <= 5u) || cur > 20 || (!fgDsg && !fgFc));
    r.fullyCharged = r.external && ((r.chgOk && chgStat == 7u) || fgFc || r.soc == 100u);
    if (r.fullyCharged && cur <= 20) r.charging = false;

    if (r.external) {
        r.adapterFamily = r.chgOk ? vbusStatToFamily(vbusStat) : 0xe0004007u;
        r.adapterMv = (r.vbusMv >= 4000u && r.vbusMv <= 22000u) ? (int32_t)r.vbusMv : 5000;
        r.adapterMa = (r.ibusMa > 0 && r.ibusMa <= 10000) ? (int32_t)r.ibusMa : 1000;
        r.adapterWatts = (int32_t)(((int64_t)r.adapterMv * r.adapterMa + 500000) / 1000000);
        if (r.adapterWatts <= 0) r.adapterWatts = 5;
    }
    return r.fgOk || r.chgOk;
}

uint32_t gBatMode;

} // namespace

class CasBattery : public IOPMPowerSource {
    OSDeclareDefaultStructors(CasBattery)
    IOWorkLoop *loop = nullptr;
    IOTimerEventSource *timer = nullptr;
    I2cBus bus = {};
    bool published = false;
    bool havePrev = false;
    uint32_t polls = 0, fails = 0;
    uint16_t lastSoc = 0xffffu;
    uint8_t lastStat0 = 0xffu, lastStat1 = 0xffu;
    bool lastExt = false, lastChg = false;

    void number(const char *key, int64_t value) {
        const OSSymbol *symbol = OSSymbol::withCString(key);
        OSNumber *n = OSNumber::withNumber((unsigned long long)value, 32);
        if (symbol && n) setPSProperty(symbol, n);
        OSSafeReleaseNULL(n);
        OSSafeReleaseNULL(symbol);
    }
    void flag(const char *key, bool value) {
        const OSSymbol *symbol = OSSymbol::withCString(key);
        if (symbol) setPSProperty(symbol, value ? kOSBooleanTrue : kOSBooleanFalse);
        OSSafeReleaseNULL(symbol);
    }

    void publishReading(const BatReading &r) {
        if (!r.sane) return;
        setBatteryInstalled(true);
        setExternalConnected(r.external);
        setExternalChargeCapable(r.external);
        setIsCharging(r.charging);
        // Guard against any accidental critical shutdown unless battery truly reports <=2% and low voltage.
        const bool critical = !r.external && r.soc <= 2u && ((r.flags & kFgFlagFd) != 0u || r.voltMv < 6600u);
        setAtCriticalLevel(critical);
        setCurrentCapacity((unsigned)r.soc);
        setMaxCapacity(100u);
        setVoltage((unsigned)r.voltMv);
        setAmperage((int)r.currMa);
        if (r.cycles > 0u && r.cycles < 10000u) setCycleCount((unsigned)r.cycles);
        const int timeRem = r.charging
            ? (r.ttfMin > 0u && r.ttfMin < 6000u ? (int)r.ttfMin : 0xffff)
            : (r.tteMin > 0u && r.tteMin < 6000u ? (int)r.tteMin : 0xffff);
        setTimeRemaining(timeRem);
        flag("FullyCharged", r.fullyCharged);
        number("InstantAmperage", r.currMa);
        if (r.tempValid) number("Temperature", r.tempC100);
        if (r.remMah > 0u) number("AppleRawCurrentCapacity", r.remMah);
        if (r.fccMah > 0u) {
            number("AppleRawMaxCapacity", r.fccMah);
            number("NominalChargeCapacity", r.fccMah);
        }
        if (r.designMah > 0u) number("DesignCapacity", r.designMah);

        OSDictionary *adapter = OSDictionary::withCapacity(5);
        if (adapter) {
            OSNumber *family = OSNumber::withNumber((unsigned long long)r.adapterFamily, 32);
            if (family) {adapter->setObject(kIOPMPSAdapterDetailsFamilyKey, family); family->release();}
            if (r.external) {
                OSNumber *w = OSNumber::withNumber((unsigned long long)r.adapterWatts, 32);
                OSNumber *mv = OSNumber::withNumber((unsigned long long)r.adapterMv, 32);
                OSNumber *ma = OSNumber::withNumber((unsigned long long)r.adapterMa, 32);
                if (w)  {adapter->setObject(kIOPMPSAdapterDetailsWattsKey, w); w->release();}
                if (mv) {adapter->setObject(kIOPMPSAdapterDetailsVoltage, mv); mv->release();}
                if (ma) {adapter->setObject(kIOPMPSAdapterDetailsAmperageKey, ma); ma->release();}
            }
            const OSSymbol *key = OSSymbol::withCString(kIOPMPSAdapterDetailsKey);
            if (key) setPSProperty(key, adapter);
            OSSafeReleaseNULL(key);
            adapter->release();
        }

        if (!published) {
            published = true;
            registerService();
            say("published IOPMPowerSource (soc=%u%% %umV %dmA ext=%u chg=%u)",
                r.soc, r.voltMv, (int)r.currMa, (unsigned)r.external, (unsigned)r.charging);
        }
        updateStatus();
    }

    static void pollAction(OSObject *owner, IOTimerEventSource *sender) {
        CasBattery *self = OSDynamicCast(CasBattery, owner);
        if (!self) return;
        self->polls++;
        BatReading r;
        const bool ok = pollHardware(self->bus, r);
        if (!ok) {
            self->fails++;
            if (self->fails <= 5u || (self->fails % 12u) == 0u) {
                say("poll #%u failed (fails=%u)", self->polls, self->fails);
            }
        } else {
            const bool changed = !self->havePrev || r.soc != self->lastSoc || r.external != self->lastExt ||
                                 r.charging != self->lastChg || r.stat0 != self->lastStat0 || r.stat1 != self->lastStat1;
            if (changed || (self->polls % 12u) == 0u) {
                say("fg(%u): soc=%u%% %umV cur=%d/%dmA cap=%u/%u/%u cyc=%u fl=%x t=%d.%02dC",
                    (unsigned)r.fgOk, r.soc, r.voltMv, (int)r.currMa, (int)r.avgCurrMa,
                    r.remMah, r.fccMah, r.designMah, r.cycles, r.flags,
                    r.tempC100 / 100, (r.tempC100 < 0 ? -r.tempC100 : r.tempC100) % 100);
                say("chg(%u): part=%02x st0=%02x st1=%02x adc=%02x vbus=%umV ibus=%dmA ext=%u chg=%u fc=%u",
                    (unsigned)r.chgOk, r.partInfo, r.stat0, r.stat1, r.adcCtrl,
                    r.vbusMv, (int)r.ibusMa, (unsigned)r.external, (unsigned)r.charging, (unsigned)r.fullyCharged);
            }
            self->havePrev = true;
            self->lastSoc = r.soc;
            self->lastExt = r.external;
            self->lastChg = r.charging;
            self->lastStat0 = r.stat0;
            self->lastStat1 = r.stat1;
            if (gBatMode >= 2u && r.sane) self->publishReading(r);
        }
        sender->setTimeoutMS(kPollMs);
    }

public:
    bool startBattery() {
        if (!mapPin(bus.sda, kTlmmSouth + kPinSda * 0x1000ULL) ||
            !mapPin(bus.scl, kTlmmSouth + kPinScl * 0x1000ULL)) {
            say("gpio 44/45 map fail");
            return false;
        }
        bus.mapped = true;
        loop = IOWorkLoop::workLoop();
        timer = IOTimerEventSource::timerEventSource(this, &CasBattery::pollAction);
        if (!loop || !timer || loop->addEventSource(timer) != kIOReturnSuccess) {
            say("workloop/timer setup fail");
            return false;
        }
        say("started (mode=%u, SE15 TLMM_SOUTH gpio %u/%u, read-only)", gBatMode, kPinSda, kPinScl);
        timer->setTimeoutMS(kInitialPollMs);
        return true;
    }
};
OSDefineMetaClassAndStructors(CasBattery, IOPMPowerSource)

extern "C" void cas_battery_start_service(uint32_t mode) {
    gBatMode = mode;
    CasBattery *bat = OSTypeAlloc(CasBattery);
    if (!bat || !bat->init() || !bat->attach(IOService::getPlatform())) {
        if (bat) bat->release();
        say("alloc/attach fail");
        return;
    }
    if (!bat->startBattery()) {
        bat->detach(IOService::getPlatform());
        bat->release();
        return;
    }
    bat->release();
}
