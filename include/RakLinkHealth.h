#pragma once

#include <cstdint>
#include <cstdlib>
#include <cstring>

struct RakLinkReport
{
    bool success = false;
    int margin = 0;
    int gateways = 0;
    int rssi = 0;
    int snr = 0;
};

// RUI3 documents comma-separated (0 = success) and older colon-separated
// (1 = success, 2 = failure) events. Do not guess the status for other formats.
inline bool parseRakLinkReport(const char *line, RakLinkReport &report)
{
    constexpr char prefix[] = "+EVT:LINKCHECK:";
    if (std::strncmp(line, prefix, sizeof(prefix) - 1) != 0)
    {
        return false;
    }
    const char *cursor = line + sizeof(prefix) - 1;
    int fields[5] = {};
    char separator = 0;
    for (int i = 0; i < 5; ++i)
    {
        // Bound each integer before conversion, including corrupt UART input.
        const char *digits = cursor;
        if (*digits == '-') { ++digits; }
        size_t count = 0;
        while (digits[count] >= '0' && digits[count] <= '9') { ++count; }
        if (count == 0 || count > 5) { return false; }
        char *end = nullptr;
        const long value = std::strtol(cursor, &end, 10);
        if (value < -32768 || value > 32767) { return false; }
        fields[i] = static_cast<int>(value);
        if (i == 4)
        {
            if (*end != '\0') { return false; }
        }
        else
        {
            if (i == 0) { separator = *end; }
            if ((separator != ',' && separator != ':') || *end != separator)
            {
                return false;
            }
            cursor = end + 1;
        }
    }
    if (fields[0] < 0 || fields[1] < 0 || fields[1] > 254 ||
        fields[2] < 0 || fields[2] > 255 ||
        (separator == ':' && fields[0] != 1 && fields[0] != 2))
    {
        return false;
    }
    report.success = (separator == ',' ? fields[0] == 0 : fields[0] == 1);
    if (report.success && fields[2] == 0) { return false; }
    report.margin = fields[1];
    report.gateways = fields[2];
    report.rssi = fields[3];
    report.snr = fields[4];
    return true;
}

class RakLinkHealth
{
public:
    enum class Result { success, failed, expired, cancelled };

    bool checkDue(uint32_t interval) const { return interval && uplinks_ >= interval - 1; }
    void checkStarted() { uplinks_ = 0; }
    void ordinaryUplinkCompleted() { if (uplinks_ != UINT32_MAX) { ++uplinks_; } }
    void networkResponse() { misses_ = 0; }
    void newSession() { uplinks_ = misses_ = 0; }
    uint32_t misses() const { return misses_; }

    void record(Result result)
    {
        switch (result)
        {
            case Result::success: ++successes; networkResponse(); break;
            case Result::failed: ++failures; ++misses_; break;
            case Result::expired: ++expirations; ++misses_; break;
            case Result::cancelled: ++cancellations; break;
        }
    }

    uint32_t successes = 0;
    uint32_t failures = 0;
    uint32_t expirations = 0;
    uint32_t cancellations = 0;

private:
    uint32_t uplinks_ = 0;
    uint32_t misses_ = 0;
};

class RakRecoveryBackoff
{
public:
    RakRecoveryBackoff(uint32_t initialMs, uint32_t maximumMs)
        : initialMs_(initialMs), maximumMs_(maximumMs), nextMs_(initialMs) {}

    uint64_t deadline() const { return deadline_; }

    uint32_t schedule(uint64_t now, uint32_t randomValue)
    {
        // Keep jitter at the ceiling too, without exceeding the configured bound.
        const uint32_t spread = nextMs_ / 10;
        const uint32_t low = nextMs_ == maximumMs_ ? nextMs_ - spread : nextMs_;
        const uint32_t high = nextMs_ + (spread < maximumMs_ - nextMs_ ? spread : maximumMs_ - nextMs_);
        const uint32_t wait = low + randomValue % (high - low + 1);
        deadline_ = now + wait;
        nextMs_ = nextMs_ >= maximumMs_ - nextMs_ ? maximumMs_ : nextMs_ * 2;
        return wait;
    }

    void reset() { deadline_ = 0; nextMs_ = initialMs_; }

private:
    uint32_t initialMs_;
    uint32_t maximumMs_;
    uint32_t nextMs_;
    uint64_t deadline_ = 0;
};
