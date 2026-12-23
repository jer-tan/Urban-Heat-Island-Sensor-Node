#include "RakModem.h"

#include <algorithm>
#include <cassert>
#include <cstdio>
#include <deque>
#include <map>
#include <string>
#include <vector>

namespace
{
constexpr char devEui[] = "0123456789ABCDEF";
constexpr char joinEui[] = "ABCDEF0123456789";
constexpr char appKey[] = "A0A1A2A3A4A5A6A7A8A9AAABACADAEAF";
constexpr char joinCommand[] = "AT+JOIN=1:0:10:1";
constexpr char sendPrefix[] = "AT+SEND=10:";
constexpr char failLink[] = "+EVT:LINKCHECK:1,0,0,0,0\r\n";
constexpr char goodLink[] = "+EVT:LINKCHECK:0,21,1,-60,11\r\n";
constexpr char done[] = "+EVT:TX_DONE\r\n";

struct Input
{
    uint32_t delay;
    std::string text;
    int newJoinStatus = -1;
    bool uartError = false;
};

class ScriptedRak final : public RakModemIo
{
public:
    uint64_t clock = 0;
    uint32_t jitter = 0;
    int njs = 1;
    uint32_t dropFirstAfterIdleMs = 0;
    bool echoWithCr = false;
    std::map<std::string, std::string> settings = {
        {"VER", "RUI_4.2.3_RAK3172"}, {"NWM", "1"}, {"NJM", "1"},
        {"BAND", "8"}, {"DEVEUI", devEui}, {"APPEUI", joinEui}, {"APPKEY", appKey},
        {"CLASS", "A"}, {"ADR", "1"}, {"CFM", "0"}, {"LINKCHECK", "0"},
        {"TXP", "3"}, {"RX1DL", "5"}, {"RX2DL", "6"}, {"RX2DR", "2"}, {"RX2FQ", "923200000"}, {"DR", "5"}
    };
    std::map<std::string, std::deque<std::vector<Input>>> overrides;
    std::vector<std::pair<uint64_t, std::string>> commands;
    std::vector<std::string> records;
    std::multimap<uint64_t, Input> scheduled;
    bool sampleReady = false;
    RakSample sample{};

    uint64_t uptimeMs() const override { return clock; }
    uint32_t random() override { return jitter; }

    void inject(Input input)
    {
        scheduled.emplace(clock + input.delay, input);
    }

    void overrideReply(const char *command, std::vector<Input> input)
    {
        overrides[command].push_back(input);
    }

    void releaseInput()
    {
        while (!scheduled.empty() && scheduled.begin()->first <= clock)
        {
            const Input &chunk = scheduled.begin()->second;
            for (const char byte : chunk.text) { incoming_.push_back(byte); }
            if (chunk.newJoinStatus >= 0) { njs = chunk.newJoinStatus; }
            error_ = error_ || chunk.uartError;
            scheduled.erase(scheduled.begin());
        }
    }

    int readByte() override
    {
        releaseInput();
        if (incoming_.empty()) { return -1; }
        const unsigned char value = incoming_.front();
        incoming_.pop_front();
        return value;
    }

    bool takeUartError() override
    {
        releaseInput();
        const bool pending = error_;
        error_ = false;
        return pending;
    }

    bool writeLine(const char *line) override
    {
        const std::string command(line);
        const bool waking = dropFirstAfterIdleMs &&
            (commands.empty() || clock - commands.back().first >= dropFirstAfterIdleMs);
        commands.emplace_back(clock, command);
        if (waking) { return true; }
        if (echoWithCr) { inject({0, command + "\r\r"}); }
        const bool send = command.find(sendPrefix) == 0;
        auto found = overrides.find(send ? "SEND" : command);
        if (found != overrides.end() && !found->second.empty())
        {
            for (const Input &input : found->second.front()) { inject(input); }
            found->second.pop_front();
            return true;
        }

        if (command == "AT")
        {
            inject({0, "OK\r\n"});
        }
        else if (command == joinCommand)
        {
            inject({0, "OK\r\n"});
            inject({6000, "+EVT:JOINED\r\n", 1});
        }
        else if (send)
        {
            assert(command.size() == std::string(sendPrefix).size() + 72);
            assert(command.substr(std::string(sendPrefix).size(), 2) == "05");
            inject({0, "OK\r\n"});
            inject({6200, done});
            if (settings["LINKCHECK"] != "0")
            {
                inject({6300, failLink});
                if (settings["LINKCHECK"] == "1") { settings["LINKCHECK"] = "0"; }
            }
        }
        else
        {
            const size_t equal = command.find('=');
            assert(command.compare(0, 3, "AT+") == 0 && equal != std::string::npos);
            const std::string name = command.substr(3, equal - 3);
            const std::string arg = command.substr(equal + 1);
            if (name == "NJS" && arg == "?")
            {
                inject({0, "AT+NJS=" + std::to_string(njs) + "\r\nOK\r\n"});
            }
            else
            {
                auto setting = settings.find(name);
                if (setting == settings.end())
                {
                    std::fputs("Unexpected AT command in RAK harness\n", stderr);
                    std::abort();
                }
                if (arg == "?") { inject({0, "AT+" + name + "=" + setting->second + "\r\nOK\r\n"}); }
                else
                {
                    setting->second = arg;
                    inject({0, "OK\r\n"});
                }
            }
        }
        return true;
    }

    void wait(uint32_t delay) override
    {
        assert(delay > 0);
        const uint64_t wake = scheduled.empty() ? clock + delay : scheduled.begin()->first;
        clock = std::min(clock + delay, wake);
        releaseInput();
    }

    bool takeSample(RakSample &value) override
    {
        if (!sampleReady) { return false; }
        value = sample;
        sampleReady = false;
        return true;
    }

    void diagnostic(const LoRaWanDiagnostic &record) override
    {
        const std::string line(record.line);
        assert(line.find(appKey) == std::string::npos);
        assert(line.find(devEui) == std::string::npos);
        assert(line.find(joinEui) == std::string::npos);
        records.push_back(line);
    }

    size_t seen(const std::string &text) const
    {
        return std::count_if(records.begin(), records.end(),
                             [&](const std::string &line) { return line.find(text) != std::string::npos; });
    }

    size_t issued(const std::string &prefix) const
    {
        return std::count_if(commands.begin(), commands.end(),
                             [&](const auto &entry) { return entry.second.find(prefix) == 0; });
    }

private:
    std::deque<unsigned char> incoming_;
    bool error_ = false;
};

class Fixture
{
public:
    explicit Fixture(const RakSettings &settings = RakSettings{}) : modem(io, settings, devEui, joinEui, appKey) {}
    ScriptedRak io;
    RakModem modem;

    uint32_t poll()
    {
        for (unsigned step = 0; step < 30; ++step)
        {
            const uint32_t wait = modem.service();
            if (wait) { return wait; }
        }
        std::fputs("RAK controller failed to yield\n", stderr);
        std::abort();
    }

    void until(uint64_t target)
    {
        while (io.clock < target)
        {
            const uint32_t wait = poll();
            if (io.clock < target)
            {
                io.wait(static_cast<uint32_t>(std::min<uint64_t>(target - io.clock, wait)));
            }
        }
        poll();
    }

    void sample(uint8_t identifier = 0)
    {
        io.sample.payload[0] = 5;
        io.sample.payload.back() = identifier;
        io.sample.queuedMs = io.clock;
        io.sampleReady = true;
        poll();
    }
};

void existingSession()
{
    Fixture f;
    f.modem.logBoot(1);
    f.io.overrideReply("AT+NJM=?", {{0, "1\r\nOK\r\n"}});
    f.sample();
    assert(f.io.clock == 0); // Every AT transaction returned on its terminal.
    assert(f.io.seen("reset_reason=1") == 1);
    assert(f.io.seen("version=RUI_4.2.3_RAK3172") == 1);
    assert(f.io.seen("region=AS923-1 band=8 mode=OTAA class=A adr=1 confirmed=0") == 1);
    assert(f.io.seen("tx_power_index=3 rx1_delay_s=5 rx2_delay_s=6 rx2_dr=2 rx2_hz=923200000") == 1);
    assert(f.io.seen("source=retained") == 1);
    assert(f.io.issued(joinCommand) == 0);
    assert(f.io.seen("result=updated") == 0);
    for (const auto &entry : f.io.commands)
    {
        const std::string &command = entry.second;
        assert(command == "AT" || command.find(sendPrefix) == 0 || command.substr(command.size() - 2) == "=?");
    }
    assert(f.io.seen("event=send_accepted seq=1") == 1);
    assert(f.io.seen("event=local_tx_done") == 0);
    f.until(6200);
    assert(f.io.seen("event=local_tx_done seq=1") == 1);
    assert(f.io.seen("event=network_downlink") == 0);
}

void modemWakeAfterIdle()
{
    Fixture f;
    // UART activity wakes the modem, but the command that woke it is lost.
    f.io.dropFirstAfterIdleMs = 1000;
    f.sample();
    f.until(10000);
    assert(f.io.issued(sendPrefix) == 1);
    assert(f.io.seen("event=local_tx_done seq=1") == 1);
    f.until(121000);
    f.sample();
    f.until(130000);
    assert(f.io.issued(sendPrefix) == 2);
    assert(f.io.seen("event=local_tx_done seq=2") == 1);
    assert(f.io.issued(joinCommand) == 0);
}

void uartStartupDiagnostics()
{
    Fixture silent;
    silent.io.overrideReply("AT", {});
    silent.io.overrideReply("AT", {});
    silent.io.overrideReply("AT+VER=?", {});
    silent.io.overrideReply("AT+NWM=?", {});
    silent.sample();
    assert(silent.io.seen("event=uart_attention result=uart_timeout rx_bytes=0") == 2);
    assert(silent.io.seen("event=uart_sync result=uart_timeout probe=VER rx_bytes=0") == 1);
    assert(silent.io.seen("reason=modem_configuration_unavailable") == 1);
    assert(silent.io.issued(sendPrefix) == 0 && silent.io.issued(joinCommand) == 0);

    Fixture missingValue;
    missingValue.io.overrideReply("AT+VER=?", {{0, "OK\r\n"}});
    missingValue.sample();
    assert(missingValue.io.seen("name=VER result=uart_timeout rx_bytes=4 malformed=0 untagged_ok=1") == 1);
    assert(missingValue.io.seen("event=uart_sync result=ready probe=NWM") == 1);
    assert(missingValue.io.issued(sendPrefix) == 1 && missingValue.io.issued(joinCommand) == 0);

    Fixture doubledCr;
    doubledCr.io.overrideReply("AT", {{0, "\r\r\nOK\r\r\n"}});
    doubledCr.io.overrideReply("AT+VER=?", {{0, "AT+VER=RUI_4.2.3_RAK3172\r\r\nOK\r\r\n"}});
    doubledCr.sample();
    assert(doubledCr.io.clock == 0);
    assert(doubledCr.io.seen("event=modem version=RUI_4.2.3_RAK3172") == 1);
    assert(doubledCr.io.issued(sendPrefix) == 1);
}

void echoedCommandBeforeReply()
{
    Fixture f;
    f.io.echoWithCr = true;
    f.io.settings["VER"] = "RUI_4.0.6_RAK3172-E";
    f.sample();
    if (!f.io.seen("event=modem version=RUI_4.0.6_RAK3172-E"))
    {
        for (const auto &record : f.io.records) { std::puts(record.c_str()); }
        std::fflush(stdout);
    }
    assert(f.io.seen("event=modem version=RUI_4.0.6_RAK3172-E") == 1);
    assert(f.io.seen("event=uart_attention result=ok rx_bytes=8 malformed=0 echo=1") == 1);
    assert(f.io.issued(sendPrefix) == 1 && f.io.issued(joinCommand) == 0);
    f.until(6200);
    assert(f.io.seen("event=local_tx_done seq=1") == 1);

    // A key-setting command can be echoed by the same modem.
    Fixture provisioned;
    provisioned.io.echoWithCr = true;
    provisioned.io.njs = 0;
    provisioned.io.settings["APPKEY"] = std::string(32, '0');
    provisioned.sample();
    provisioned.until(6000);
    assert(provisioned.io.seen("name=APPKEY result=updated") == 1);
    assert(provisioned.io.issued(joinCommand) == 1 && provisioned.io.issued(sendPrefix) == 1);
}

void joinSessions()
{
    Fixture normal;
    normal.io.njs = 0;
    normal.sample();
    assert(normal.io.issued(joinCommand) == 1 && normal.io.issued(sendPrefix) == 0);
    normal.until(6000);
    assert(normal.io.seen("source=otaa established_ms=6000 joined=1") == 1);
    assert(normal.io.issued(sendPrefix) == 1);

    Fixture delayed;
    delayed.io.njs = 0;
    delayed.io.overrideReply(joinCommand, {{0, "OK\r\n"}, {23500, "+EVT:JOI"}, {23502, "NED\r\n", 1}});
    delayed.sample(1);
    delayed.until(20000);
    delayed.sample(2);
    assert(delayed.io.issued(sendPrefix) == 0);
    delayed.until(23502);
    assert(delayed.io.seen("source=otaa established_ms=23502") == 1);
    assert(delayed.io.commands.back().second.back() == '2');

    Fixture missingEvent;
    missingEvent.io.njs = 0;
    missingEvent.io.overrideReply(joinCommand, {{0, "OK\r\n"}, {6000, "", 1}});
    missingEvent.sample();
    missingEvent.until(65000);
    assert(missingEvent.io.seen("source=otaa_status") == 1);
    assert(missingEvent.io.issued(joinCommand) == 1);

    Fixture lateEvent;
    lateEvent.io.njs = 0;
    lateEvent.io.overrideReply(joinCommand, {{0, "OK\r\n"}, {70000, "+EVT:JOINED\r\n", 1}});
    lateEvent.sample();
    lateEvent.until(110000);
    assert(lateEvent.io.issued(joinCommand) == 1);
    assert(lateEvent.io.seen("source=retained") == 1);
    assert(lateEvent.io.seen("established_ms=70000") == 0);

    Fixture delayedStatus;
    delayedStatus.io.njs = 0;
    delayedStatus.io.overrideReply(joinCommand, {{0, "OK\r\n"}, {6000, "+EVT:JOINED\r\n"}, {10000, "", 1}});
    delayedStatus.sample();
    delayedStatus.until(11000);
    assert(delayedStatus.io.seen("reason=joined_event_status_pending") == 1);
    assert(delayedStatus.io.seen("source=otaa established_ms=6000") == 1);
    assert(delayedStatus.io.issued(joinCommand) == 1);
}

void temporaryUartFailure()
{
    Fixture f;
    f.sample();
    f.until(119999);
    // A false substring, a partial NJS and a late bare OK cannot force an OTAA.
    f.io.overrideReply("AT+NJS=?", {{10, "something OK\r\nO\rK\r\nAT+NJS=0"}});
    f.until(120000);
    f.sample();
    assert(f.io.seen("state=status_retry reason=status_unavailable") == 1);
    assert(f.io.issued(sendPrefix) == 1);
    f.io.inject({0, "\r\nOK\r\n"});
    f.io.overrideReply("AT+VER=?", {{0, "OK\r\n"}, {15, "AT+VER=RUI_4.2.3_RAK3172\r\nOK\r\n"}});
    f.until(127000);
    assert(f.io.seen("event=uart_sync result=ready") == 1);
    assert(f.io.issued(joinCommand) == 0);
    f.until(240000);
    f.sample();
    assert(f.io.issued(sendPrefix) == 2 && f.io.seen("source=retained") == 1);
}

void longRunningSession()
{
    RakSettings baseline;
    baseline.linkCheckEveryUplinks = 30;
    Fixture f(baseline);
    for (unsigned i = 0; i < 455; ++i)
    {
        const uint64_t slot = uint64_t(i) * baseline.sendIntervalMs;
        f.until(slot);
        f.sample(static_cast<uint8_t>(i));
        f.until(slot + 7000);
        if (i == 89)
        {
            assert(f.io.seen("result=failed reason=modem_report") == 3);
            assert(f.io.issued(joinCommand) == 0);
        }
    }
    assert(f.io.issued(sendPrefix) == 455);
    assert(f.io.seen("event=local_tx_done seq=") == 455);
    assert(f.io.seen("result=failed reason=modem_report") == 15);
    assert(f.io.issued(joinCommand) == 0);
    assert(f.io.seen("source=retained") == 1);
}

void prolongedOutage(bool enableRecovery)
{
    RakSettings settings;
    settings.rejoinSuspectedSession = enableRecovery;
    Fixture f(settings);
    if (enableRecovery)
    {
        // An unsuccessful forced probe can leave the original local session joined.
        f.io.overrideReply(joinCommand, {{0, "OK\r\n"}, {6200, "+EVT:JOIN_FAILED_RX_TIMEOUT\r\n"}});
    }
    for (unsigned i = 0; i < 1443; ++i)
    {
        const uint64_t slot = uint64_t(i) * settings.sendIntervalMs;
        f.until(slot);
        f.sample();
        f.until(slot + 7500);
    }
    assert(f.io.seen("state=suspect reason=prolonged_no_network_response") == 1);
    assert(f.io.issued(joinCommand) == (enableRecovery ? 1U : 0U));
    assert(f.io.issued(sendPrefix) == (enableRecovery ? 1442U : 1443U));
    assert(f.io.seen("source=retained") == 1);
    assert(f.io.seen("source=otaa established_ms=") == 0);
    if (enableRecovery) { assert(f.io.seen("forced_rejoins=1 forced=1 reason=prolonged_no_network_response") == 1); }
}

void explicitSessionLossAndRecoveryBackoff()
{
    Fixture lost;
    lost.io.overrideReply("SEND", {{0, "AT_NO_NETWORK_JOINED\r\n", 0}});
    lost.sample();
    assert(lost.io.seen("event=session_end reason=modem_not_joined") == 1);
    lost.until(59999);
    assert(lost.io.issued(joinCommand) == 0);
    lost.until(66000);
    assert(lost.io.issued(joinCommand) == 1);
    assert(lost.io.seen("source=otaa established_ms=66000") == 1);
    assert(lost.io.seen("forced_rejoins=0 forced=0 reason=modem_not_joined") == 1);

    Fixture f;
    f.io.njs = 0;
    f.io.jitter = 321089;
    for (unsigned i = 0; i < 9; ++i)
    {
        f.io.overrideReply(joinCommand, {{0, "OK\r\n"}, {6000, "+EVT:JOIN FAILED\r\n"}});
    }
    f.sample();
    f.until(27000000);
    std::vector<uint64_t> attempts;
    for (const auto &entry : f.io.commands)
    {
        if (entry.second == joinCommand) { attempts.push_back(entry.first); }
    }
    assert(attempts.size() == 10);
    const uint32_t minimum[] = {60000, 120000, 240000, 480000, 960000, 1920000, 3840000, 6480000, 6480000};
    for (size_t i = 1; i < attempts.size(); ++i)
    {
        const uint64_t backoff = attempts[i] - attempts[i - 1] - 6000;
        const uint32_t maximum = i >= 8 ? 7200000 : minimum[i - 1] + minimum[i - 1] / 10;
        assert(backoff >= minimum[i - 1] && backoff <= maximum);
    }
    assert(f.io.seen("source=otaa established_ms=") == 1);
    assert(f.io.issued(sendPrefix) == 1);
}

void delayedTxAndInterleavedEvents()
{
    RakSettings settings;
    settings.linkCheckEveryUplinks = 1;
    Fixture f(settings);
    f.io.overrideReply("SEND", {{0, "OK\r\n"}, {6000, "+EVT:RX_1:-70:8:UNICAST:1:1234\r\n"},
        {12001, "+EVT:TX_DONE garbage\r\n"}, {19500, "+EVT:LINKCHECK:0,21,1,-60,11\r\n"},
        {20000, "+EVT:TX_"}, {20005, "DONE\r\n"}});
    f.sample();
    assert(f.io.seen("event=send_accepted") == 1);
    f.until(19000);
    assert(f.io.seen("event=network_downlink window=1") == 1 && f.io.seen("event=local_tx_done") == 0);
    f.until(20005);
    assert(f.io.seen("event=local_tx_done") == 1);
    assert(f.io.seen("result=success margin_db=21 gateways=1 downlink_rssi=-60 downlink_snr=11 last_network_ms=19500") == 1);
    assert(f.io.seen("event=tx_timeout") == 0 && f.io.issued(sendPrefix) == 1);

    Fixture expired(settings);
    expired.io.overrideReply("SEND", {{0, "OK\r\n"}, {2000, done}, {110000, goodLink}});
    expired.sample();
    expired.until(120000);
    assert(expired.io.seen("result=expired reason=report_missing") == 1);
    expired.sample();
    expired.until(128000);
    assert(expired.io.issued(sendPrefix) == 2);
    assert(expired.io.issued("AT+LINKCHECK=1") == 1);
    assert(expired.io.seen("event=linkcheck seq=2 result=success") == 0);
}

void timeoutAndLateTerminal()
{
    RakSettings settings;
    settings.linkCheckEveryUplinks = 1;
    Fixture f(settings);
    f.io.overrideReply("SEND", {{0, "OK\r\n"}, {110000, done}, {110001, goodLink}});
    f.sample();
    f.until(119000);
    assert(f.io.seen("event=tx_timeout seq=1 at_accepted=1") == 1);
    assert(f.io.seen("result=cancelled reason=tx_completion_missing") == 1);
    assert(f.io.seen("event=local_tx_done") == 0);
    f.sample(7);
    f.until(124999);
    assert(f.io.issued(sendPrefix) == 1);
    f.until(132000);
    assert(f.io.issued(sendPrefix) == 2);
    assert(f.io.seen("event=local_tx_done seq=2") == 1 && f.io.issued(joinCommand) == 0);

    Fixture unacknowledged;
    unacknowledged.io.overrideReply("SEND", {{6000, done}});
    unacknowledged.sample();
    assert(unacknowledged.io.seen("at_result=uart_timeout") == 1);
    unacknowledged.until(119000);
    assert(unacknowledged.io.seen("event=tx_timeout seq=1 at_accepted=0") == 1);
    assert(unacknowledged.io.seen("event=local_tx_done") == 0);
    assert(unacknowledged.io.issued(sendPrefix) == 1);
}

void busyAndPayloadRejections()
{
    RakSettings settings;
    settings.linkCheckEveryUplinks = 1;
    Fixture busy(settings);
    busy.io.jitter = 1;
    busy.io.overrideReply("SEND", {{0, "AT_BUSY_ERROR\r\n"}});
    busy.io.overrideReply("SEND", {{0, "AT_BUSY_ERROR\r\n"}});
    busy.sample();
    busy.until(3000);
    assert(busy.io.issued(sendPrefix) == 1);
    busy.until(3001);
    assert(busy.io.issued(sendPrefix) == 2);
    busy.until(9000);
    assert(busy.io.issued(sendPrefix) == 2 && busy.io.seen("event=send_busy") == 2);
    assert(busy.io.issued("AT+LINKCHECK=0") == 1);
    assert(busy.io.seen("result=cancelled reason=busy") == 1);
    assert(busy.io.issued(joinCommand) == 0);

    Fixture safeRetry;
    safeRetry.io.overrideReply("SEND", {{0, "AT_BUSY_ERROR\r\n"}});
    safeRetry.sample(0x12);
    const std::string firstCommand = safeRetry.io.commands.back().second;
    safeRetry.until(1000);
    safeRetry.sample(0x34);
    safeRetry.until(3000);
    assert(safeRetry.io.commands.back().second == firstCommand);
    safeRetry.until(120000);
    assert(safeRetry.io.issued(sendPrefix) == 3 && safeRetry.io.commands.back().second.back() == '4');
    assert(safeRetry.io.seen("event=local_tx_done seq=1") == 1);

    Fixture supportedUnknown(settings);
    supportedUnknown.io.settings["DR"] = "2";
    supportedUnknown.io.overrideReply("SEND", {{0, "AT_PARAM_ERROR\r\n+EVT:TX_DONE\r\n" + std::string(failLink)}});
    supportedUnknown.sample();
    supportedUnknown.until(110000);
    assert(supportedUnknown.io.issued(sendPrefix) == 1);
    assert(supportedUnknown.io.seen("reason=modem_parameter dr=2 dwell=unknown bytes=36") == 1);
    assert(supportedUnknown.io.seen("event=local_tx_done") == 0);
    assert(supportedUnknown.io.seen("result=cancelled reason=parameter") == 1);
    assert(supportedUnknown.io.seen("result=failed reason=modem_report") == 0);
    assert(supportedUnknown.io.issued(joinCommand) == 0);

    settings.uplinkDwell = RakSettings::UplinkDwell::ms400;
    Fixture preflight(settings);
    preflight.io.settings["DR"] = "2";
    preflight.sample();
    assert(preflight.io.seen("reason=as923_dwell_capacity dr=2 dwell=400ms bytes=36") == 1);
    assert(preflight.io.issued(sendPrefix) == 0 && preflight.io.issued("AT+LINKCHECK=1") == 0);
    preflight.io.settings["DR"] = "3";
    preflight.until(120000);
    preflight.sample();
    assert(preflight.io.issued(sendPrefix) == 1 && preflight.io.issued(joinCommand) == 0);

    Fixture disabled(settings);
    disabled.io.settings["LINKCHECK"] = "2";
    disabled.io.overrideReply("AT+LINKCHECK=0", {{0, "AT_ERROR\r\n"}});
    disabled.sample();
    disabled.until(7000);
    assert(disabled.io.issued(sendPrefix) == 1 && disabled.io.issued("AT+LINKCHECK=1") == 0);
    assert(disabled.io.seen("event=linkcheck_mode result=unavailable") == 1);
}

void resumeFromDr2CapacityRejection()
{
    Fixture f;
    f.io.settings["DR"] = "2";
    f.io.overrideReply("SEND", {{0, "AT_PARAM_ERROR\r\n"}});
    f.sample(1);
    assert(f.io.issued("AT+DR=3") == 0);
    f.until(124999);
    f.sample(2);
    assert(f.io.issued(sendPrefix) == 1);
    f.until(125000);
    assert(f.io.issued("AT+DR=3") == 1);
    assert(f.io.seen("event=dr_bootstrap from=2 target=3 current=3 result=ok") == 1);
    assert(f.io.issued(sendPrefix) == 2 && f.io.commands.back().second.back() == '2');
    assert(f.io.issued("AT+ADR=0") == 0 && f.io.issued(joinCommand) == 0);

    // If ADR later chooses DR2 again, the host won't fight the network rate.
    f.until(244999);
    f.io.settings["DR"] = "2";
    f.io.overrideReply("SEND", {{0, "AT_PARAM_ERROR\r\n"}});
    f.sample();
    f.until(370000);
    f.sample();
    assert(f.io.issued("AT+DR=3") == 1);

    RakSettings settings;
    settings.tryDr3AfterDr2Rejection = false;
    Fixture disabled(settings);
    disabled.io.settings["DR"] = "2";
    disabled.io.overrideReply("SEND", {{0, "AT_PARAM_ERROR\r\n"}});
    disabled.sample();
    disabled.until(125000);
    disabled.sample();
    assert(disabled.io.issued("AT+DR=3") == 0 && disabled.io.issued(sendPrefix) == 2);
}

void modemRestartOverflowAndCredentials()
{
    Fixture restarted;
    restarted.io.overrideReply("SEND", {{0, "OK\r\n"}});
    restarted.sample();
    restarted.io.inject({1000, "RAKwireless RAK3172\r\nVersion: RUI_4.2.3_RAK3172\r\nCurrent Work Mode: LoRaWAN.\r\n", 0});
    restarted.until(70000);
    assert(restarted.io.seen("state=modem_starting reason=startup_banner") == 1);
    assert(restarted.io.seen("event=tx_interrupted seq=1 reason=modem_restart") == 1);
    assert(restarted.io.issued("AT+VER=?") >= 2);
    assert(restarted.io.issued(joinCommand) == 1);
    assert(restarted.io.issued("AT+APPKEY=") == restarted.io.issued("AT+APPKEY=?"));
    assert(restarted.io.issued(sendPrefix) == 1);

    Fixture retainedAfterRestart;
    retainedAfterRestart.sample();
    retainedAfterRestart.until(8000);
    retainedAfterRestart.io.inject({0, "RAKwireless RAK3172\r\n"});
    retainedAfterRestart.until(120000);
    retainedAfterRestart.sample();
    assert(retainedAfterRestart.io.issued(sendPrefix) == 2);
    assert(retainedAfterRestart.io.issued(joinCommand) == 0);

    Fixture overflow;
    overflow.io.overrideReply("AT+NJS=?", {{1, std::string(600, 'X') + "\r\nOK\r\n"},
        {3, "\r\nAT+NJS=1\r\nOK\r\n", -1, true}});
    overflow.sample();
    overflow.until(120000);
    overflow.sample();
    overflow.until(135000);
    assert(overflow.io.seen("event=uart_error") == 1);
    assert(overflow.io.seen("malformed_lines=1") == 1);
    assert(overflow.io.issued(sendPrefix) == 2);
    assert(overflow.io.issued(joinCommand) == 0);

    Fixture changedKey;
    changedKey.io.settings["APPKEY"] = std::string(32, '0');
    changedKey.io.overrideReply("AT+APPKEY=A0A1A2A3A4A5A6A7A8A9AAABACADAEAF",
                                {{0, std::string("AT+APPKEY=") + appKey + "\r\nAT_PARAM_ERROR\r\n"}});
    changedKey.sample();
    assert(changedKey.io.seen("name=APPKEY result=parameter") == 1);
    changedKey.until(20000);
    assert(changedKey.io.seen("reason=settings_changed") == 1);
    assert(changedKey.io.issued(joinCommand) == 1);
}

void uptimeRolloverAndMalformedLinkReports()
{
    RakLinkReport report;
    assert(parseRakLinkReport("+EVT:LINKCHECK:0,21,1,-60,11", report) && report.success);
    assert(parseRakLinkReport("+EVT:LINKCHECK:1:21:1:-60:11", report) && report.success);
    assert(parseRakLinkReport("+EVT:LINKCHECK:2:0:0:0:0", report) && !report.success);
    for (const char *bad : {"+EVT:LINKCHECK:0,1", "+EVT:LINKCHECK:0,1,0,-60,1",
         "+EVT:LINKCHECK:0,1:1,-60,1", "+EVT:LINKCHECK:0:1:1:-60:1",
         "+EVT:LINKCHECK:0,1,1,-60,1garbage", "+EVT:LINKCHECK:0,-1,1,-60,1",
         "+EVT:LINKCHECK:99999999999999999999,1,1,-60,1"})
    {
        assert(!parseRakLinkReport(bad, report));
    }

    Fixture f;
    const uint64_t epoch = uint64_t(UINT32_MAX) - 3000;
    f.io.clock = epoch;
    f.io.njs = 0;
    f.sample();
    f.until(epoch + 6000);
    assert(f.io.issued(sendPrefix) == 1);
    f.until(epoch + 125999);
    f.sample();
    assert(f.io.issued(sendPrefix) == 1);
    f.until(epoch + 126000);
    assert(f.io.issued(sendPrefix) == 2 && f.io.issued(joinCommand) == 1);
    assert(f.io.seen("established_ms=4294970295") == 1);
}
}

int main()
{
    echoedCommandBeforeReply();
    modemWakeAfterIdle();
    uartStartupDiagnostics();
    existingSession();
    joinSessions();
    temporaryUartFailure();
    longRunningSession();
    prolongedOutage(false);
    prolongedOutage(true);
    explicitSessionLossAndRecoveryBackoff();
    delayedTxAndInterleavedEvents();
    timeoutAndLateTerminal();
    busyAndPayloadRejections();
    resumeFromDr2CapacityRejection();
    modemRestartOverflowAndCredentials();
    uptimeRolloverAndMalformedLinkReports();
    std::puts("RAK tests passed (ASan/UBSan): UART startup, OTAA, LinkCheck, delayed TX, DR2 recovery, backoff and 48-hour soak");
}
