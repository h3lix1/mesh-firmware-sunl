// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>

// All updates and USB reads run on the main thread. ISRs only latch events for that thread.
namespace lr2021wake
{
enum class Cause : uint8_t {
    Direct,
    RadioFault,
    Radio,
    Button,
    USB,
    Charger,
    Bluetooth,
    Battery,
    GPS,
    Position,
    Telemetry,
    Environment,
    NodeInfo,
    Warning,
    Watchdog,
    Shutdown,
    Timer,
    Other,
    Count
};
constexpr size_t causeCount = static_cast<size_t>(Cause::Count);
constexpr size_t capacity = 32;
constexpr uint32_t nonce = 0x4d545300;

inline const char *name(Cause reason)
{
    static const char *const names[] = {"direct",    "radio_fault", "radio",    "button",   "usb",       "charger",
                                        "bluetooth", "battery",     "gps",      "position", "telemetry", "environment",
                                        "nodeinfo",  "indicator",   "watchdog", "shutdown", "timer",     "other"};
    static_assert(sizeof(names) / sizeof(*names) == causeCount);
    return names[static_cast<size_t>(reason)];
}

inline Cause deadline(const char *thread)
{
    if (thread) {
        static const struct {
            const char *thread;
            Cause cause;
        } tasks[] = {{"Power", Cause::Battery},
                     {"GPS", Cause::GPS},
                     {"Position", Cause::Position},
                     {"DeviceTelemetry", Cause::Telemetry},
                     {"EnvironmentTelemetry", Cause::Environment},
                     {"NodeInfo", Cause::NodeInfo},
                     {"StatusLEDModule", Cause::Warning}};
        for (auto &task : tasks)
            if (strcmp(thread, task.thread) == 0)
                return task.cause;
    }
    return Cause::Timer;
}

#ifdef X1_WAKE_TIMING
struct Timing {
    uint32_t dbUs = 0, dbAttempts = 0, dbSaved = 0;
    uint32_t boardUs = 0, radioUs = 0, tasksUs = 0, passes = 0;
    uint32_t powerUs = 0, adcUs = 0;
};
#endif

struct Window {
    uint64_t at = 0;
    uint64_t asleep = 0;
    uint64_t awake = 0;
    Cause cause = Cause::Other;
#ifdef X1_WAKE_TIMING
    Timing times = {};
#endif
};

struct Totals {
    uint64_t awake = 0;
    uint64_t longest = 0;
    uint32_t count = 0;
    void add(uint64_t us)
    {
        count++;
        awake += us;
        if (us > longest)
            longest = us;
    }
};

// Decimal conversion happens only on request. Both embedded printf variants need not support %llu.
class Line
{
    char *out;
    size_t left;
    bool valid = true;

    void append(char c)
    {
        if (left < 2) {
            valid = false;
            return;
        }
        *out++ = c;
        --left;
        *out = 0;
    }

  public:
    Line(char *buf, size_t len) : out(buf), left(len) {}
    void text(const char *s)
    {
        while (*s)
            append(*s++);
    }
    void number(const char *label, uint64_t n)
    {
        text(label);
        char digits[20];
        size_t i = 0;
        do {
            digits[i++] = '0' + n % 10;
            n /= 10;
        } while (n);
        while (i)
            append(digits[--i]);
    }
    bool ok() const { return valid; }
};

class History
{
    Window events[capacity] = {};
    Window current;
    bool open = false;
    uint64_t asleep = 0;
    Totals all, bins[causeCount] = {};

  public:
    uint32_t sessions = 0, errors = 0, relays = 0, airErrors = 0;
    uint64_t offloadMs = 0;
#ifdef X1_WAKE_TIMING
    bool dbPending = false;
    uint32_t dbLastMs = 0, dbSaveUs = 0, dbSaves = 0;
    Timing *timing() { return open ? &current.times : nullptr; }
#endif

    // Only successful waits start a new window. Connect time and the initial boot are excluded.
    void wake(uint64_t before, uint64_t after, Cause cause)
    {
        if (after <= before || (open && before < current.at))
            return;
        finish(before);
        current = {after, after - before, 0, cause};
        open = true;
    }

    void radioResult(bool addressed, bool fault)
    {
        if (open && current.cause == Cause::Radio) {
            if (fault)
                current.cause = Cause::RadioFault;
            else if (addressed)
                current.cause = Cause::Direct;
        }
    }

    void finish(uint64_t now)
    {
        if (!open || now < current.at)
            return;
        current.awake = now - current.at;
        events[all.count % capacity] = current;
        asleep += current.asleep;
        all.add(current.awake);
        bins[static_cast<size_t>(current.cause)].add(current.awake);
        open = false;
    }

    bool page(uint8_t index, uint64_t now, char *buf, size_t len) const
    {
        const auto recent = all.count < capacity ? all.count : capacity;
        Line out(buf, len);
        out.number("MTS2 ", index);
        if (!index) {
            out.number(" wakes=", all.count);
            out.number(" sleep_us=", asleep);
            out.number(" awake_us=", all.awake);
            out.number(" max_us=", all.longest);
            out.number(" causes=", causeCount);
            out.number(" recent=", recent);
            out.number(" uptime_us=", now);
            out.number(" sessions=", sessions);
            out.number(" errors=", errors);
            out.number(" relays=", relays);
            out.number(" air_errors=", airErrors);
            out.number(" offload_ms=", offloadMs);
        } else if (index <= causeCount) {
            const auto &v = bins[index - 1];
            out.text(" reason=");
            out.text(name(static_cast<Cause>(index - 1)));
            out.number(" count=", v.count);
            out.number(" awake_us=", v.awake);
            out.number(" max_us=", v.longest);
#ifdef X1_WAKE_TIMING
        } else if (index == 31) {
            out.number(" uptime_us=", now);
            out.number(" db_pending=", dbPending);
            out.number(" db_last_ms=", dbLastMs);
            out.number(" db_save_us=", dbSaveUs);
            out.number(" db_saves=", dbSaves);
#endif
        } else if (index >= 32 && size_t(index - 32) < recent) {
            const auto seq = all.count - (index - 32);
            const auto &v = events[(seq - 1) % capacity];
            out.number(" seq=", seq);
            out.number(" at_us=", v.at);
            out.text(" reason=");
            out.text(name(v.cause));
            out.number(" sleep_us=", v.asleep);
            out.number(" awake_us=", v.awake);
#ifdef X1_WAKE_TIMING
            const auto &t = v.times;
            out.number(" passes=", t.passes);
            out.number(" db_us=", t.dbUs);
            out.number(" db_attempts=", t.dbAttempts);
            out.number(" db_saved=", t.dbSaved);
            out.number(" board_us=", t.boardUs);
            out.number(" radio_us=", t.radioUs);
            out.number(" tasks_us=", t.tasksUs);
            out.number(" power_us=", t.powerUs);
            out.number(" adc_us=", t.adcUs);
#endif
        } else {
            return false;
        }
        return out.ok();
    }
};

inline History history;
} // namespace lr2021wake
