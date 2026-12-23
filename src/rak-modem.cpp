#include "RakModem.h"

#include <algorithm>
#include <cinttypes>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <strings.h>

namespace
{
constexpr int BAND_AS923_1 = 8;
constexpr char PORT_PREFIX[] = "10:";
constexpr char HEX[] = "0123456789ABCDEF";
constexpr uint32_t MAX_IDLE_MS = 60000;
constexpr uint32_t UART_IDLE_MS = 1000;
constexpr uint32_t ATTENTION_TIMEOUT_MS = 200;
constexpr uint32_t AT_POLL_FALLBACK_MS = 20;
constexpr uint32_t PARTIAL_LINE_MS = 250;
constexpr uint32_t MODEM_STARTUP_MS = 3000;
constexpr uint32_t BUSY_RETRY_MS = 3000;

bool startsWith(const char *text, const char *prefix)
{
    return std::strncmp(text, prefix, std::strlen(prefix)) == 0;
}

bool hexValue(const char *text, size_t length)
{
    return std::strlen(text) == length && std::strspn(text, "0123456789ABCDEFabcdef") == length;
}

bool decimal(const char *text, int minValue, int maxValue, int &value)
{
    // The largest queried value is a frequency in Hz. Bound the conversion before strtol.
    const char *digits = *text == '-' ? text + 1 : text;
    const size_t count = std::strspn(digits, "0123456789");
    if (count == 0 || count > 9 || digits[count] != '\0') { return false; }
    const long parsed = std::strtol(text, nullptr, 10);
    if (parsed < minValue || parsed > maxValue) { return false; }
    value = static_cast<int>(parsed);
    return true;
}

bool firmwareVersion(const char *value)
{
    const char *version = startsWith(value, "RUI_") ? value + 4 : value;
    if (*version < '0' || *version > '9' || !std::strchr(version, '.')) { return false; }
    return version[std::strspn(version, "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789._-")] == '\0';
}

bool unicastDownlink(const char *text)
{
    constexpr size_t prefixSize = sizeof("+EVT:RX_1:") - 1;
    const char *cursor = text + prefixSize;
    // Validate metadata without recording the application data.
    for (int field = 0; field < 2; ++field)
    {
        const char *end = std::strchr(cursor, ':');
        char number[8] = {};
        if (!end || static_cast<size_t>(end - cursor) >= sizeof(number)) { return false; }
        std::memcpy(number, cursor, end - cursor);
        int ignored;
        if (!decimal(number, -32768, 32767, ignored)) { return false; }
        cursor = end + 1;
    }
    if (!startsWith(cursor, "UNICAST:")) { return false; }
    cursor += sizeof("UNICAST:") - 1;
    const char *end = cursor + std::strspn(cursor, "0123456789");
    if (end == cursor || end - cursor > 3 || *end != ':') { return false; }
    const char *payload = end + 1;
    const size_t length = std::strlen(payload);
    return length % 2 == 0 && hexValue(payload, length);
}

uint32_t until(uint64_t time, uint64_t deadline)
{
    return time >= deadline ? 0 : static_cast<uint32_t>(std::min<uint64_t>(deadline - time, MAX_IDLE_MS));
}

const char *dwellName(RakSettings::UplinkDwell dwell)
{
    switch (dwell)
    {
        case RakSettings::UplinkDwell::ms400: return "400ms";
        case RakSettings::UplinkDwell::disabled: return "disabled";
        default: return "unknown";
    }
}

unsigned long long ms(uint64_t value) { return static_cast<unsigned long long>(value); }
}

RakModem::RakModem(RakModemIo &io, const RakSettings &settings,
                   const char *devEui, const char *joinEui, const char *appKey)
    : io_(io), settings_(settings), devEui_(devEui), joinEui_(joinEui), appKey_(appKey),
      joinBackoff_(settings.joinRetryInitialMs, settings.joinRetryMaximumMs) {}

void RakModem::emit(const char *format, ...)
{
    LoRaWanDiagnostic record{};
    const int prefix = std::snprintf(record.line, sizeof(record.line), "LORA ms=%llu ", ms(now()));
    va_list args;
    va_start(args, format);
    std::vsnprintf(record.line + prefix, sizeof(record.line) - prefix, format, args);
    va_end(args);
    io_.diagnostic(record);
}

void RakModem::logBoot(int resetReason)
{
    emit("event=boot reset_reason=%d interval_ms=%" PRIu32 " linkcheck_interval=%" PRIu32
         " stale_rejoin=%" PRIu32 " dr3_bootstrap=%u",
         resetReason, settings_.sendIntervalMs, settings_.linkCheckEveryUplinks,
         static_cast<uint32_t>(settings_.rejoinSuspectedSession), static_cast<unsigned>(settings_.tryDr3AfterDr2Rejection));
}

void RakModem::logCounts()
{
    emit("event=tx_totals seq=%" PRIu32 " attempts=%" PRIu32 " accepted=%" PRIu32
         " local_tx_done=%" PRIu32 " busy=%" PRIu32 " payload_rejections=%" PRIu32 " tx_timeouts=%" PRIu32,
         counts_.slots, counts_.sends, counts_.accepted, counts_.txDone,
         counts_.busy, counts_.payloadRejected, counts_.txTimeouts);
    emit("event=health_totals join_attempts=%" PRIu32 " joined=%" PRIu32 " forced_rejoins=%" PRIu32
         " join_timeouts=%" PRIu32 " at_timeouts=%" PRIu32 " uart_errors=%" PRIu32
         " malformed_lines=%" PRIu32 " unattributed_events=%" PRIu32,
         counts_.joins, counts_.joined, counts_.forcedJoins, counts_.joinTimeouts,
         counts_.atTimeouts, counts_.uartErrors, counts_.badLines, counts_.strayEvents);
    char lastResponse[24] = "unknown";
    if (networkSeen_) { std::snprintf(lastResponse, sizeof(lastResponse), "%llu", ms(lastNetworkMs_)); }
    emit("event=link_totals success=%" PRIu32 " failed=%" PRIu32 " expired=%" PRIu32 " cancelled=%" PRIu32 " misses=%" PRIu32 " last_network_ms=%s",
         link_.successes, link_.failures, link_.expirations, link_.cancellations, link_.misses(), lastResponse);
    if (sessionOpen_)
    {
        emit("event=session_age observed_ms=%llu age_ms=%llu since=%s",
             ms(sessionMs_), ms(now() - sessionMs_), sessionEstablished_ ? "join" : "observation");
    }
}

const char *RakModem::resultName(AtResult result)
{
    switch (result)
    {
        case AtResult::waiting: return "waiting";
        case AtResult::ok: return "ok";
        case AtResult::busy: return "busy";
        case AtResult::notJoined: return "not_joined";
        case AtResult::parameter: return "parameter";
        case AtResult::overflow: return "overflow";
        case AtResult::unknownCommand: return "command_not_found";
        case AtResult::error: return "modem_error";
        case AtResult::timeout: return "uart_timeout";
        case AtResult::interrupted: return "uart_interrupted";
        case AtResult::blocked: return "uart_unsynchronized";
    }
    return "unknown";
}

void RakModem::uartFault()
{
    ++counts_.uartErrors;
    length_ = 0;
    discardLine_ = true;
    desynchronized_ = verifyStatus_ = true;
    if (reply_.result == AtResult::waiting) { reply_.result = AtResult::interrupted; }
    emit("event=uart_error count=%" PRIu32, counts_.uartErrors);
}

void RakModem::pump(bool stopAtTerminal)
{
    if (io_.takeUartError()) { uartFault(); }
    if (!discardLine_ && length_ && now() - lastByteMs_ >= PARTIAL_LINE_MS)
    {
        length_ = 0;
        discardLine_ = true;
        ++counts_.badLines;
    }
    // All UART input goes through the same framer, including input before a command.
    for (size_t count = 0; count < 2048; ++count)
    {
        const int byte = io_.readByte();
        if (byte < 0) { return; }
        ++counts_.rxBytes;
        feed(static_cast<char>(byte));
        if (stopAtTerminal && reply_.result != AtResult::waiting) { return; }
    }
}

void RakModem::feed(char byte)
{
    if (byte == '\n')
    {
        if (!discardLine_ && length_)
        {
            if (buffer_[length_ - 1] == '\r') { --length_; }
            buffer_[length_] = '\0';
            if (length_) { line(buffer_); }
        }
        length_ = 0;
        discardLine_ = false;
        return;
    }
    if (discardLine_) { return; }
    if (byte == '\r')
    {
        if (!length_) { return; }
        // RUI3 can terminate the command echo with CR and then start its
        // reply immediately. Recognize only the exact outstanding command.
        if (commandEcho_ && reply_.result == AtResult::waiting &&
            length_ == std::strlen(commandEcho_) && std::memcmp(buffer_, commandEcho_, length_) == 0)
        {
            reply_.echoSeen = true;
            length_ = 0;
            return;
        }
        if (buffer_[length_ - 1] == '\r')
        {
            lastByteMs_ = now();
            return;
        }
    }
    if (length_ == sizeof(buffer_) - 1 || (length_ && buffer_[length_ - 1] == '\r') ||
        (byte != '\r' && (byte < ' ' || byte > '~')))
    {
        ++counts_.badLines;
        discardLine_ = true;
        return;
    }
    lastByteMs_ = now();
    buffer_[length_++] = byte;
}

void RakModem::line(const char *text)
{
    if (event(text)) { return; }
    struct Terminal { const char *line; AtResult result; };
    static constexpr Terminal terminals[] = {
        {"OK", AtResult::ok}, {"AT_BUSY_ERROR", AtResult::busy},
        {"AT_NO_NETWORK_JOINED", AtResult::notJoined}, {"AT_PARAM_ERROR", AtResult::parameter},
        {"AT_TEST_PARAM_OVERFLOW", AtResult::overflow}, {"AT_ERROR", AtResult::error},
        {"AT_RX_ERROR", AtResult::error}, {"AT_NO_CLASSB_ENABLE", AtResult::error},
        {"AT_COMMAND_NOT_FOUND", AtResult::unknownCommand}
    };
    for (const auto &terminal : terminals)
    {
        if (std::strcmp(text, terminal.line) != 0) { continue; }
        if (reply_.result == AtResult::waiting)
        {
            // A query must supply its own value before an OK can complete it.
            if (terminal.result != AtResult::ok || !queryName_ || reply_.value[0])
            {
                reply_.result = terminal.result;
            }
            else { reply_.untaggedOk = true; }
        }
        else if (terminal.result == AtResult::notJoined && tx_.active && now() <= tx_.deadline)
        {
            if (tx_.checking) { linkResult(RakLinkHealth::Result::cancelled, "not_joined"); }
            tx_ = Tx{};
            setStatus(Status::notJoined);
            joinRetry("modem_not_joined");
            emit("event=tx_rejected seq=%" PRIu32 " reason=not_joined", counts_.slots);
        }
        return;
    }
    if (reply_.result != AtResult::waiting || !queryName_) { return; }
    const size_t nameLength = std::strlen(queryName_);
    const char *value = nullptr;
    if (startsWith(text, "AT+") && std::strncmp(text + 3, queryName_, nameLength) == 0 &&
        text[3 + nameLength] == '=')
    {
        value = text + 4 + nameLength;
    }
    else if (bareValue_ && (std::strcmp(text, "0") == 0 || std::strcmp(text, "1") == 0))
    {
        value = text;
    }
    if (value && value[0] && std::strcmp(value, "?") != 0 && std::strlen(value) < sizeof(reply_.value))
    {
        if (reply_.value[0] && std::strcmp(reply_.value, value) != 0)
        {
            ++counts_.badLines;
            desynchronized_ = verifyStatus_ = true;
            reply_.result = AtResult::interrupted;
            return;
        }
        std::strcpy(reply_.value, value);
    }
}

bool RakModem::event(const char *text)
{
    if (startsWith(text, "RAKwireless RAK3172") || startsWith(text, "Current Work Mode: "))
    {
        restartSeen_ = true;
        desynchronized_ = true;
        if (reply_.result == AtResult::waiting) { reply_.result = AtResult::interrupted; }
        return true;
    }
    if (!startsWith(text, "+EVT:")) { return false; }
    if (restartSeen_)
    {
        ++counts_.strayEvents;
        return true;
    }

    const char *kind = text + sizeof("+EVT:") - 1;
    if (std::strcmp(kind, "JOINED") == 0 || std::strcmp(kind, "JOIN FAILED") == 0 ||
        std::strcmp(kind, "JOIN_FAILED") == 0 || startsWith(kind, "JOIN_FAILED_"))
    {
        if (join_.active && join_.accepted && join_.event == JoinEvent::none && now() <= join_.deadline)
        {
            join_.event = std::strcmp(kind, "JOINED") == 0 ? JoinEvent::joined : JoinEvent::failed;
            join_.eventMs = now();
        }
        else { ++counts_.strayEvents; }
    }
    else if (std::strcmp(kind, "TX_DONE") == 0)
    {
        if (tx_.active && tx_.accepted && !tx_.done && now() <= tx_.deadline)
        {
            tx_.done = true;
            ++counts_.txDone;
            emit("event=local_tx_done seq=%" PRIu32 " count=%" PRIu32, counts_.slots, counts_.txDone);
        }
        else { ++counts_.strayEvents; }
    }
    else if (startsWith(kind, "LINKCHECK:"))
    {
        RakLinkReport report;
        if (!parseRakLinkReport(text, report)) { ++counts_.badLines; }
        else if (tx_.active && tx_.accepted && tx_.checking && !tx_.reportReceived && now() <= tx_.deadline)
        {
            tx_.reportReceived = true;
            tx_.report = report;
            tx_.reportMs = now();
        }
        else { ++counts_.strayEvents; }
    }
    else if ((startsWith(kind, "RX_1:") || startsWith(kind, "RX_2:")) && unicastDownlink(text))
    {
        networkResponse(now());
        emit("event=network_downlink window=%c last_network_ms=%llu", kind[3], ms(lastNetworkMs_));
    }
    else if (std::strcmp(kind, "SEND_CONFIRMED_OK") == 0 || std::strcmp(kind, "SEND_CONFIRMED_FAILED") == 0)
    {
        ++counts_.strayEvents;
        emit("event=unexpected_confirmed_result");
    }
    return true;
}

RakModem::AtReply RakModem::transact(const char *at, const char *tag, bool allowBare, AtTransaction transaction)
{
    pump();
    if (restartSeen_ || (desynchronized_ && transaction == AtTransaction::regular)) { return AtReply{}; }
    queryName_ = tag;
    commandEcho_ = at;
    bareValue_ = allowBare;
    reply_ = AtReply{};
    reply_.result = AtResult::waiting;
    reply_.issued = true;
    const bool attention = transaction == AtTransaction::attention;
    const uint32_t rxBytesBefore = counts_.rxBytes;
    const uint32_t malformedBefore = counts_.badLines;
    commandStarted_ = true;
    lastCommandMs_ = now();
    const uint64_t deadline = lastCommandMs_ + (attention ? ATTENTION_TIMEOUT_MS : settings_.atTimeoutMs);
    if (!io_.writeLine(at)) { uartFault(); }
    while (reply_.result == AtResult::waiting)
    {
        pump(true);
        if (reply_.result != AtResult::waiting) { break; }
        const uint32_t wait = until(now(), deadline);
        if (!wait)
        {
            ++counts_.atTimeouts;
            reply_.result = AtResult::timeout;
            desynchronized_ = true;
            if (!attention) { verifyStatus_ = true; }
            break;
        }
        // Normally woken by the UART callback. Check the ring during an AT
        // transaction in case an RX notification was delayed or missed.
        io_.wait(std::min(wait, AT_POLL_FALLBACK_MS));
    }
    reply_.rxBytes = counts_.rxBytes - rxBytesBefore;
    reply_.malformedLines = counts_.badLines - malformedBefore;
    const AtReply result = reply_;
    reply_ = AtReply{};
    queryName_ = nullptr;
    commandEcho_ = nullptr;
    return result;
}

void RakModem::wakeIfIdle()
{
    if (commandStarted_ && now() - lastCommandMs_ < UART_IDLE_MS) { return; }
    // Some RUI3 builds can lose the command that wakes the modem's UART.
    // AT is read-only. Its bare OK cannot clear an outstanding sync fault.
    const AtReply reply = transact("AT", nullptr, false, AtTransaction::attention);
    if (reply.issued && (!configured_ || reply.result != AtResult::ok))
    {
        emit("event=uart_attention result=%s rx_bytes=%" PRIu32 " malformed=%" PRIu32 " echo=%u",
             resultName(reply.result), reply.rxBytes, reply.malformedLines, static_cast<unsigned>(reply.echoSeen));
    }
}

bool RakModem::synchronize()
{
    if (!desynchronized_) { return true; }
    // After missing a terminal, a bare OK cannot fence the next setter/SEND.
    // Alternate tagged probes so a late value from a failed probe is ignored.
    const bool mode = alternateProbe_;
    alternateProbe_ = !alternateProbe_;
    const char *tag = mode ? "NWM" : "VER";
    const AtReply reply = transact(mode ? "AT+NWM=?" : "AT+VER=?", tag, false, AtTransaction::fence);
    int ignored;
    const bool synchronized = reply.result == AtResult::ok &&
        (mode ? decimal(reply.value, 0, 2, ignored) : firmwareVersion(reply.value));
    desynchronized_ = !synchronized;
    const char *result = resultName(reply.result);
    if (reply.result == AtResult::ok) { result = synchronized ? "ready" : "invalid_probe_value"; }
    emit("event=uart_sync result=%s probe=%s rx_bytes=%" PRIu32 " malformed=%" PRIu32 " untagged_ok=%u echo=%u",
         result, tag, reply.rxBytes, reply.malformedLines,
         static_cast<unsigned>(reply.untaggedOk), static_cast<unsigned>(reply.echoSeen));
    return synchronized;
}

RakModem::AtReply RakModem::query(const char *name, bool allowBare)
{
    wakeIfIdle();
    if (!synchronize()) { return AtReply{}; }
    char at[32];
    std::snprintf(at, sizeof(at), "AT+%s=?", name);
    const AtReply reply = transact(at, name, allowBare);
    if (reply.result == AtResult::timeout || reply.result == AtResult::interrupted)
    {
        alternateProbe_ = std::strcmp(name, "VER") == 0;
    }
    if (reply.result != AtResult::ok)
    {
        emit("event=at_query name=%s result=%s rx_bytes=%" PRIu32 " malformed=%" PRIu32 " untagged_ok=%u",
             name, resultName(reply.result), reply.rxBytes, reply.malformedLines, static_cast<unsigned>(reply.untaggedOk));
    }
    return reply;
}

RakModem::AtReply RakModem::command(const char *name, const char *argument)
{
    wakeIfIdle();
    if (!synchronize()) { return AtReply{}; }
    char at[sizeof("AT+SEND=") - 1 + sizeof(PORT_PREFIX) + LoRaWanPayload{}.size() * 2];
    const int length = std::snprintf(at, sizeof(at), "AT+%s=%s", name, argument);
    if (length < 0 || static_cast<size_t>(length) >= sizeof(at)) { return AtReply{}; }
    const AtReply reply = transact(at, nullptr);
    if (reply.result != AtResult::ok)
    {
        alternateProbe_ = false;
        emit("event=at_command name=%s result=%s rx_bytes=%" PRIu32 " malformed=%" PRIu32,
             name, resultName(reply.result), reply.rxBytes, reply.malformedLines);
    }
    return reply;
}

int RakModem::number(const char *name, int minValue, int maxValue)
{
    const AtReply reply = query(name);
    int value;
    return reply.result == AtResult::ok && decimal(reply.value, minValue, maxValue, value) ? value : -1;
}

RakModem::Status RakModem::queryStatus()
{
    const int status = number("NJS", 0, 1);
    if (status < 0) { return Status::unknown; }
    return status == 1 ? Status::joined : Status::notJoined;
}

void RakModem::setStatus(Status status)
{
    if (status_ != status)
    {
        const char *name = status == Status::joined ? "joined" :
                           status == Status::notJoined ? "not_joined" : "unknown";
        emit("event=local_status value=%s", name);
        status_ = status;
    }
    if (status == Status::notJoined) { closeSession("modem_not_joined"); }
}

void RakModem::openSession(const char *source, uint64_t observedMs, bool established)
{
    sessionOpen_ = true;
    sessionEstablished_ = established;
    sessionMs_ = proofReferenceMs_ = observedMs;
    radioInfoDue_ = true;
    link_.newSession();
    staleReported_ = staleRejoinUsed_ = false;
    dr2PayloadRejected_ = dr3Tried_ = false;
    if (established)
    {
        if (!networkSeen_ || lastNetworkMs_ < observedMs) { lastNetworkMs_ = observedMs; }
        networkSeen_ = true;
        proofReferenceMs_ = lastNetworkMs_;
        emit("event=session source=%s established_ms=%llu joined=%" PRIu32, source, ms(sessionMs_), counts_.joined);
    }
    else { emit("event=session source=%s observed_ms=%llu established_ms=unknown", source, ms(sessionMs_)); }
}

void RakModem::closeSession(const char *reason)
{
    if (!sessionOpen_) { return; }
    emit("event=session_end reason=%s age_ms=%llu since=%s", reason, ms(now() - sessionMs_),
         sessionEstablished_ ? "join" : "observation");
    sessionOpen_ = false;
}

void RakModem::networkResponse(uint64_t receivedMs)
{
    if (!networkSeen_ || receivedMs > lastNetworkMs_) { lastNetworkMs_ = receivedMs; }
    proofReferenceMs_ = std::max(proofReferenceMs_, receivedMs);
    networkSeen_ = true;
    staleReported_ = staleRejoinUsed_ = false;
    link_.networkResponse();
}

void RakModem::statusRetry(const char *reason)
{
    setStatus(Status::unknown);
    verifyStatus_ = true;
    busyRetryAt_ = 0;
    const uint32_t wait = statusBackoff_.schedule(now(), io_.random());
    emit("event=recovery state=status_retry reason=%s wait_ms=%" PRIu32, reason, wait);
}

void RakModem::joinRetry(const char *reason)
{
    const uint32_t wait = joinBackoff_.schedule(now(), io_.random());
    emit("event=recovery state=join_backoff reason=%s wait_ms=%" PRIu32, reason, wait);
}

bool RakModem::setting(const char *name, const char *value, bool identity)
{
    const bool joinMode = std::strcmp(name, "NJM") == 0;
    const bool region = std::strcmp(name, "BAND") == 0;
    const AtReply current = query(name, joinMode);
    if (current.result != AtResult::ok) { return false; }

    int ignored;
    bool valid;
    if (identity) { valid = hexValue(current.value, std::strlen(value)); }
    else if (std::strcmp(name, "CLASS") == 0)
    {
        valid = (std::strlen(current.value) == 1 && std::strchr("ABC", current.value[0])) ||
                startsWith(current.value, "B:S");
    }
    else { valid = decimal(current.value, 0, region ? 12 : 1, ignored); }
    if (!valid)
    {
        emit("event=configuration name=%s result=unreadable", name);
        // A masked identity readback is insufficient reason to overwrite an active session.
        return identity && status_ == Status::joined;
    }
    if (strcasecmp(current.value, value) == 0) { return true; }

    const AtReply written = command(name, value);
    if ((identity || joinMode || region) && status_ == Status::joined && written.issued &&
        (written.result == AtResult::ok || written.result == AtResult::timeout || written.result == AtResult::interrupted))
    {
        settingsRequireJoin_ = true;
    }
    if (written.result != AtResult::ok) { return false; }
    emit("event=configuration name=%s result=updated", name);
    return true;
}

bool RakModem::configure()
{
    const AtReply version = query("VER");
    emit("event=modem version=%s", version.result == AtResult::ok && firmwareVersion(version.value) ?
         version.value : "unknown");

    const int mode = number("NWM", 0, 2);
    if (mode < 0) { return false; }
    if (mode != 1)
    {
        // RUI3 restarts to change NWM. Re-read the mode after settling instead of waiting for OK.
        if (!desynchronized_ && !restartSeen_)
        {
            io_.writeLine("AT+NWM=1");
            radioHoldUntil_ = now() + MODEM_STARTUP_MS;
            desynchronized_ = true;
            emit("event=recovery state=modem_starting reason=mode_change");
        }
        return false;
    }

    const Status local = queryStatus();
    setStatus(local);
    if (local == Status::unknown) { return false; }

    char band[3];
    std::snprintf(band, sizeof(band), "%d", BAND_AS923_1);
    if (!setting("NJM", "1") || !setting("BAND", band) ||
        !setting("DEVEUI", devEui_, true) || !setting("APPEUI", joinEui_, true) ||
        !setting("APPKEY", appKey_, true) || !setting("CLASS", "A") ||
        !setting("ADR", "1") || !setting("CFM", "0"))
    {
        return false;
    }
    emit("event=configuration region=AS923-1 band=%d mode=OTAA class=A adr=1 confirmed=0 dwell=%s",
         BAND_AS923_1, dwellName(settings_.uplinkDwell));
    return true;
}

bool RakModem::clearLinkCheck()
{
    if (!clearLinkCheck_) { return true; }
    const int mode = number("LINKCHECK", 0, 2);
    const bool off = mode == 0 || (mode > 0 && command("LINKCHECK", "0").result == AtResult::ok);
    clearLinkCheck_ = !off;
    if (!off) { emit("event=linkcheck_mode result=unavailable"); }
    return off;
}

void RakModem::radioInfo()
{
    radioInfoDue_ = false;
    const int power = number("TXP", 0, 15);
    const int rx1Delay = number("RX1DL", 1, 15);
    rx2Delay_ = number("RX2DL", 2, 16);
    const int rx2Rate = number("RX2DR", 0, 15);
    const int rx2Frequency = number("RX2FQ", 1, 999999999);
    emit("event=radio tx_power_index=%d rx1_delay_s=%d rx2_delay_s=%d rx2_dr=%d rx2_hz=%d"
         " channels=unavailable nbtrans=unavailable fcnt=unavailable",
         power, rx1Delay, rx2Delay_, rx2Rate, rx2Frequency);
}

void RakModem::modemRestart()
{
    restartSeen_ = false;
    if (tx_.checking) { linkResult(RakLinkHealth::Result::cancelled, "modem_restart"); }
    if (tx_.active) { emit("event=tx_interrupted seq=%" PRIu32 " reason=modem_restart", counts_.slots); }
    tx_ = Tx{};
    if (join_.active || sessionOpen_) { joinRetry("modem_restart"); }
    join_ = Join{};
    busyRetryAt_ = 0;
    clearLinkCheck_ = radioInfoDue_ = true;
    configured_ = false;
    radioHoldUntil_ = now() + MODEM_STARTUP_MS;
    setStatus(Status::unknown);
    verifyStatus_ = true;
    emit("event=recovery state=modem_starting reason=startup_banner");
}

void RakModem::startJoin(const char *reason, bool forced)
{
    const uint64_t started = now();
    const AtReply reply = command("JOIN", "1:0:10:1");
    if (reply.issued)
    {
        ++counts_.joins;
        if (forced) { ++counts_.forcedJoins; }
        emit("event=join_attempt attempt=%" PRIu32 " forced_rejoins=%" PRIu32 " forced=%" PRIu32 " reason=%s at_result=%s request_ms=%llu",
             counts_.joins, counts_.forcedJoins, static_cast<uint32_t>(forced), reason,
             resultName(reply.result), ms(started));
    }
    if (reply.result == AtResult::ok || reply.result == AtResult::timeout || reply.result == AtResult::interrupted)
    {
        join_.active = true;
        join_.accepted = reply.result == AtResult::ok;
        join_.forced = forced;
        join_.deadline = started + settings_.joinTimeoutMs;
        join_.reason = reason;
        return;
    }
    joinRetry(reason);
}

void RakModem::finishJoin()
{
    const Status local = queryStatus();
    if (local == Status::unknown)
    {
        statusRetry("join_status_unavailable");
        return;
    }
    if (join_.event == JoinEvent::joined && local == Status::notJoined && now() < join_.deadline)
    {
        statusRetry("joined_event_status_pending");
        return;
    }
    statusBackoff_.reset();
    verifyStatus_ = false;
    const bool expired = join_.event == JoinEvent::none;
    if (expired)
    {
        ++counts_.joinTimeouts;
        radioHoldUntil_ = now() + settings_.lateEventGuardMs;
        emit("event=join_timeout local_status=%s", local == Status::joined ? "joined" : "not_joined");
    }
    setStatus(local);
    // Before a regular attempt NJS was explicitly 0. With a forced attempt NJS=1
    // may still describe the prior session, so also require an in-window JOINED event.
    if (local == Status::joined && (!join_.forced || join_.event == JoinEvent::joined))
    {
        ++counts_.joined;
        settingsRequireJoin_ = false;
        joinBackoff_.reset();
        closeSession("replaced");
        if (join_.event == JoinEvent::joined) { openSession("otaa", join_.eventMs, true); }
        else { openSession("otaa_status", now(), false); }
    }
    else
    {
        emit("event=join_unverified reason=%s outcome=%s", join_.reason,
             expired ? "timeout" : join_.event == JoinEvent::failed ? "failed" : "status_mismatch");
        joinRetry(join_.reason);
    }
    join_ = Join{};
}

bool RakModem::considerStaleSession()
{
    if (!settings_.staleSessionMs || !settings_.staleSessionMissedChecks ||
        now() - proofReferenceMs_ < settings_.staleSessionMs ||
        link_.misses() < settings_.staleSessionMissedChecks)
    {
        return false;
    }
    if (!staleReported_)
    {
        staleReported_ = true;
        emit("event=recovery state=suspect reason=prolonged_no_network_response age_ms=%llu misses=%" PRIu32 " enabled=%" PRIu32,
             ms(now() - proofReferenceMs_), link_.misses(), static_cast<uint32_t>(settings_.rejoinSuspectedSession));
    }
    if (!settings_.rejoinSuspectedSession || staleRejoinUsed_ || now() < joinBackoff_.deadline()) { return false; }
    staleRejoinUsed_ = true;
    startJoin("prolonged_no_network_response", true);
    return true;
}

void RakModem::rejectPayload(const char *reason)
{
    ++counts_.payloadRejected;
    if (dataRate_ == 2 && settings_.uplinkDwell != RakSettings::UplinkDwell::disabled)
    {
        dr2PayloadRejected_ = true;
    }
    emit("event=payload_rejected seq=%" PRIu32 " reason=%s dr=%d dwell=%s bytes=%" PRIu32 " count=%" PRIu32,
         counts_.slots, reason, dataRate_, dwellName(settings_.uplinkDwell),
         static_cast<uint32_t>(sample_.payload.size()), counts_.payloadRejected);
}

void RakModem::tryHigherDataRate()
{
    if (!settings_.tryDr3AfterDr2Rejection || !dr2PayloadRejected_ || dr3Tried_ || dataRate_ != 2) { return; }
    // AS923 DR3 is the lowest rate that fits the entire v5 payload at 400 ms.
    // Try once for this session and leave ADR enabled for subsequent MAC updates.
    dr3Tried_ = true;
    const AtReply changed = command("DR", "3");
    if (changed.result == AtResult::ok) { dataRate_ = number("DR", 0, 15); }
    emit("event=dr_bootstrap from=2 target=3 current=%d result=%s", dataRate_, resultName(changed.result));
}

void RakModem::startSample()
{
    nextSlot_ = now() + settings_.sendIntervalMs;
    ++counts_.slots;
    const Status local = queryStatus();
    setStatus(local);
    if (local == Status::unknown)
    {
        statusRetry("status_unavailable");
        emit("event=sample_skipped seq=%" PRIu32 " reason=status_unavailable", counts_.slots);
        return;
    }
    if (local == Status::notJoined)
    {
        joinRetry("modem_not_joined");
        emit("event=sample_skipped seq=%" PRIu32 " reason=not_joined", counts_.slots);
        return;
    }
    if (considerStaleSession()) { return; }
    if (counts_.slots == 1 || counts_.slots % 30 == 0)
    {
        logCounts();
        radioInfoDue_ = true;
    }
    if (radioInfoDue_) { radioInfo(); }
    dataRate_ = number("DR", 0, 15);
    if (dataRate_ != 2) { dr2PayloadRejected_ = false; }
    tryHigherDataRate();

    // RP002 AS923 application capacity (before FOpts): at 400 ms DR0/1 are
    // unavailable and DR2 has 11 bytes. At DR3 it has 53; with dwell off the
    // minimum is 51. Those latter limits accommodate v5 plus all 15 FOpts bytes.
    static_assert(LoRaWanPayload{}.size() + 15 <= 51, "Review AS923 payload preflight");
    if (settings_.uplinkDwell == RakSettings::UplinkDwell::ms400 && dataRate_ >= 0 && dataRate_ <= 2)
    {
        rejectPayload("as923_dwell_capacity");
        return;
    }
    sendSample(false);
}

void RakModem::sendSample(bool retry)
{
    const bool linkModeKnown = clearLinkCheck();
    bool checking = false;
    if (!retry && linkModeKnown && now() >= linkHoldUntil_ && link_.checkDue(settings_.linkCheckEveryUplinks))
    {
        link_.checkStarted();
        const AtReply arm = command("LINKCHECK", "1");
        checking = arm.result == AtResult::ok;
        if (!checking)
        {
            linkResult(RakLinkHealth::Result::cancelled, "arm_failed");
        }
    }

    char argument[sizeof(PORT_PREFIX) + LoRaWanPayload{}.size() * 2];
    size_t index = sizeof(PORT_PREFIX) - 1;
    std::memcpy(argument, PORT_PREFIX, index);
    for (const uint8_t byte : sample_.payload)
    {
        argument[index++] = HEX[byte >> 4];
        argument[index++] = HEX[byte & 0x0f];
    }
    argument[index] = '\0';
    const uint64_t started = now();
    const AtReply reply = command("SEND", argument);
    if (reply.issued)
    {
        ++counts_.sends;
        emit("event=send_attempt seq=%" PRIu32 " attempt=%" PRIu32 " retry=%" PRIu32 " request_ms=%llu sample_ms=%llu dr=%d dwell=%s at_result=%s",
             counts_.slots, counts_.sends, static_cast<uint32_t>(retry), ms(started), ms(sample_.queuedMs),
             dataRate_, dwellName(settings_.uplinkDwell), resultName(reply.result));
    }

    if (reply.result == AtResult::ok)
    {
        dr2PayloadRejected_ = false;
        ++counts_.accepted;
        tx_.active = tx_.accepted = true;
        tx_.checking = checking;
        tx_.deadline = started + settings_.txTimeoutMs;
        emit("event=send_accepted seq=%" PRIu32 " count=%" PRIu32 " linkcheck=%" PRIu32, counts_.slots, counts_.accepted,
             static_cast<uint32_t>(checking));
        return;
    }
    if (checking) { linkResult(RakLinkHealth::Result::cancelled, resultName(reply.result)); }

    switch (reply.result)
    {
        case AtResult::busy:
            ++counts_.busy;
            if (!retry) { busyRetryAt_ = now() + BUSY_RETRY_MS + io_.random() % 1001; }
            emit("event=send_busy seq=%" PRIu32 " count=%" PRIu32 " retry_in_ms=%" PRIu32, counts_.slots, counts_.busy,
                 retry ? uint32_t{0} : static_cast<uint32_t>(busyRetryAt_ - now()));
            break;
        case AtResult::notJoined:
            setStatus(Status::notJoined);
            joinRetry("modem_not_joined");
            break;
        case AtResult::parameter:
        case AtResult::overflow:
            rejectPayload("modem_parameter");
            // The MAC may still send a control-only frame. Keep its events out of the next send.
            radioHoldUntil_ = started + settings_.txTimeoutMs + settings_.lateEventGuardMs;
            break;
        case AtResult::timeout:
        case AtResult::interrupted:
            // Acceptance is unknown. The modem may still be working on the frame.
            tx_.active = true;
            tx_.deadline = started + settings_.txTimeoutMs;
            break;
        case AtResult::blocked:
            statusRetry("uart_unsynchronized");
            break;
        default:
            statusRetry("modem_command_error");
            break;
    }
}

void RakModem::linkResult(RakLinkHealth::Result result, const char *reason)
{
    link_.record(result);
    linkHoldUntil_ = now() + settings_.txTimeoutMs;
    const char *name;
    switch (result)
    {
        case RakLinkHealth::Result::success: name = "success"; break;
        case RakLinkHealth::Result::failed: name = "failed"; break;
        case RakLinkHealth::Result::expired: name = "expired"; break;
        case RakLinkHealth::Result::cancelled: name = "cancelled"; break;
        default: name = "unknown"; break;
    }
    if (result == RakLinkHealth::Result::expired || result == RakLinkHealth::Result::cancelled)
    {
        clearLinkCheck_ = true;
    }
    if (result == RakLinkHealth::Result::success)
    {
        networkResponse(tx_.reportMs);
        const auto &report = tx_.report;
        emit("event=linkcheck seq=%" PRIu32 " result=%s margin_db=%d gateways=%d downlink_rssi=%d downlink_snr=%d last_network_ms=%llu",
             counts_.slots, name, report.margin, report.gateways, report.rssi, report.snr, ms(lastNetworkMs_));
    }
    else { emit("event=linkcheck seq=%" PRIu32 " result=%s reason=%s", counts_.slots, name, reason); }
}

void RakModem::finishTx()
{
    if (!tx_.done)
    {
        ++counts_.txTimeouts;
        emit("event=tx_timeout seq=%" PRIu32 " at_accepted=%" PRIu32 " count=%" PRIu32, counts_.slots,
             static_cast<uint32_t>(tx_.accepted), counts_.txTimeouts);
        if (tx_.checking) { linkResult(RakLinkHealth::Result::cancelled, "tx_completion_missing"); }
        verifyStatus_ = true;
        radioHoldUntil_ = now() + settings_.lateEventGuardMs;
    }
    else
    {
        if (!tx_.checking) { link_.ordinaryUplinkCompleted(); }
        else if (!tx_.reportReceived) { linkResult(RakLinkHealth::Result::expired, "report_missing"); }
        else if (tx_.report.success) { linkResult(RakLinkHealth::Result::success, "report"); }
        else { linkResult(RakLinkHealth::Result::failed, "modem_report"); }

        const uint32_t rx2GuardMs = rx2Delay_ > 0 ? static_cast<uint32_t>(rx2Delay_ + 1) * 1000 : 17000;
        radioHoldUntil_ = now() + rx2GuardMs;
    }
    tx_ = Tx{};
}

uint32_t RakModem::service()
{
    pump();
    if (restartSeen_) { modemRestart(); }
    if (join_.active)
    {
        if (join_.event == JoinEvent::none && now() < join_.deadline) { return until(now(), join_.deadline); }
        if (now() < statusBackoff_.deadline()) { return until(now(), statusBackoff_.deadline()); }
        finishJoin();
        return 0;
    }
    if (tx_.active)
    {
        if (now() >= tx_.deadline || (tx_.done && (!tx_.checking || tx_.reportReceived)))
        {
            finishTx();
            return 0;
        }
        return until(now(), tx_.deadline);
    }
    if (now() < radioHoldUntil_) { return until(now(), radioHoldUntil_); }
    if (now() < statusBackoff_.deadline()) { return until(now(), statusBackoff_.deadline()); }

    if (!configured_)
    {
        configured_ = configure();
        if (!configured_)
        {
            statusRetry("modem_configuration_unavailable");
            return 0;
        }
        verifyStatus_ = false;
        statusBackoff_.reset();
    }
    if (verifyStatus_)
    {
        const Status local = queryStatus();
        setStatus(local);
        if (local == Status::unknown)
        {
            statusRetry("status_unavailable");
            return 0;
        }
        verifyStatus_ = false;
        statusBackoff_.reset();
        if (local == Status::notJoined) { joinRetry("modem_not_joined"); }
    }
    if (status_ == Status::notJoined || settingsRequireJoin_)
    {
        if (now() < joinBackoff_.deadline()) { return until(now(), joinBackoff_.deadline()); }
        // A previous attempt may have completed after its event deadline.
        const Status local = queryStatus();
        setStatus(local);
        if (local == Status::unknown)
        {
            statusRetry("status_unavailable_before_join");
            return 0;
        }
        if (local == Status::notJoined || settingsRequireJoin_)
        {
            startJoin(settingsRequireJoin_ ? "settings_changed" : "modem_not_joined", local == Status::joined);
            return 0;
        }
        joinBackoff_.reset();
    }

    if (!sessionOpen_) { openSession("retained", now(), false); }
    if (busyRetryAt_)
    {
        if (now() < busyRetryAt_) { return until(now(), busyRetryAt_); }
        busyRetryAt_ = 0;
        sendSample(true);
        return 0;
    }
    if (now() < nextSlot_) { return until(now(), nextSlot_); }
    if (!io_.takeSample(sample_)) { return MAX_IDLE_MS; }
    startSample();
    return 0;
}
