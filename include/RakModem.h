#pragma once

#include "Rak3172.h"
#include "RakLinkHealth.h"

struct RakSettings
{
    enum class UplinkDwell { unknown, ms400, disabled };

    uint32_t sendIntervalMs = 120000;
    uint32_t linkCheckEveryUplinks = 120; // Zero disables scheduled checks.
    uint32_t atTimeoutMs = 1500;
    uint32_t joinTimeoutMs = 45000;
    uint32_t joinRetryInitialMs = 60000;
    uint32_t joinRetryMaximumMs = 7200000;
    uint32_t txTimeoutMs = 105000;
    uint32_t lateEventGuardMs = 20000;
    UplinkDwell uplinkDwell = UplinkDwell::unknown;
    bool tryDr3AfterDr2Rejection = true;
    uint32_t staleSessionMs = 24UL * 60 * 60 * 1000;
    uint32_t staleSessionMissedChecks = 6;
    bool rejoinSuspectedSession = false;
};

struct RakSample
{
    LoRaWanPayload payload;
    uint64_t queuedMs;
};

class RakModemIo
{
public:
    virtual uint64_t uptimeMs() const = 0;
    virtual uint32_t random() = 0;
    virtual int readByte() = 0; // Nonblocking, -1 when no data is ready.
    virtual bool takeUartError() = 0;
    virtual bool writeLine(const char *line) = 0;
    virtual void wait(uint32_t ms) = 0;
    virtual bool takeSample(RakSample &sample) = 0;
    virtual void diagnostic(const LoRaWanDiagnostic &record) = 0;
protected:
    ~RakModemIo() = default;
};

// Owned by the LoRaWAN task. Only it reads UART or submits AT commands.
class RakModem
{
public:
    RakModem(RakModemIo &io, const RakSettings &settings,
             const char *devEui, const char *joinEui, const char *appKey);
    uint32_t service(); // Next timer in ms. UART or a new sample can wake the task earlier.
    void logBoot(int resetReason);

private:
    enum class AtResult { waiting, ok, busy, notJoined, parameter, overflow, unknownCommand, error, timeout, interrupted, blocked };
    enum class AtTransaction { regular, fence, attention };
    enum class Status { unknown, notJoined, joined };
    enum class JoinEvent { none, joined, failed };

    struct AtReply
    {
        AtResult result = AtResult::blocked;
        bool issued = false;
        bool untaggedOk = false;
        bool echoSeen = false;
        uint32_t rxBytes = 0;
        uint32_t malformedLines = 0;
        char value[64] = {};
    };

    struct Join
    {
        bool active = false;
        bool forced = false;
        bool accepted = false;
        JoinEvent event = JoinEvent::none;
        uint64_t eventMs = 0;
        uint64_t deadline = 0;
        const char *reason = "not_joined";
    };

    struct Tx
    {
        bool active = false;
        bool accepted = false;
        bool done = false;
        bool checking = false;
        bool reportReceived = false;
        RakLinkReport report;
        uint64_t reportMs = 0;
        uint64_t deadline = 0;
    };

    struct Counts
    {
        uint32_t slots = 0, sends = 0, accepted = 0, txDone = 0;
        uint32_t busy = 0, payloadRejected = 0, txTimeouts = 0;
        uint32_t joins = 0, joined = 0, forcedJoins = 0, joinTimeouts = 0;
        uint32_t atTimeouts = 0, uartErrors = 0, rxBytes = 0, badLines = 0, strayEvents = 0;
    };

    uint64_t now() const { return io_.uptimeMs(); }
    void emit(const char *format, ...) __attribute__((format(printf, 2, 3)));
    void logCounts();
    void pump(bool stopAtTerminal = false);
    void feed(char byte);
    void line(const char *text);
    bool event(const char *text);
    void uartFault();
    AtReply transact(const char *command, const char *query, bool allowBare = false,
                     AtTransaction transaction = AtTransaction::regular);
    void wakeIfIdle();
    AtReply command(const char *name, const char *argument);
    AtReply query(const char *name, bool allowBare = false);
    bool synchronize();
    static const char *resultName(AtResult result);
    int number(const char *name, int minValue, int maxValue);
    bool setting(const char *name, const char *value, bool identity = false);
    bool configure();
    bool clearLinkCheck();
    void radioInfo();
    Status queryStatus();
    void setStatus(Status status);
    void openSession(const char *source, uint64_t observedMs, bool established);
    void closeSession(const char *reason);
    void networkResponse(uint64_t receivedMs);
    void statusRetry(const char *reason);
    void joinRetry(const char *reason);
    void modemRestart();
    void startJoin(const char *reason, bool forced);
    void finishJoin();
    bool considerStaleSession();
    void startSample();
    void tryHigherDataRate();
    void sendSample(bool retry);
    void finishTx();
    void linkResult(RakLinkHealth::Result result, const char *reason);
    void rejectPayload(const char *reason);

    RakModemIo &io_;
    const RakSettings settings_;
    const char *const devEui_;
    const char *const joinEui_;
    const char *const appKey_;
    RakRecoveryBackoff statusBackoff_{5000, 60000};
    RakRecoveryBackoff joinBackoff_;
    RakLinkHealth link_;
    Counts counts_;

    AtReply reply_;
    const char *queryName_ = nullptr;
    const char *commandEcho_ = nullptr;
    uint64_t lastCommandMs_ = 0;
    bool commandStarted_ = false;
    bool bareValue_ = false;
    bool desynchronized_ = false;
    bool alternateProbe_ = false;
    bool discardLine_ = false;
    char buffer_[544] = {};
    size_t length_ = 0;
    uint64_t lastByteMs_ = 0;
    bool restartSeen_ = false;
    bool configured_ = false;
    bool verifyStatus_ = true;
    bool settingsRequireJoin_ = false;
    bool clearLinkCheck_ = true;
    bool radioInfoDue_ = true;
    Status status_ = Status::unknown;
    Join join_;
    Tx tx_;

    bool sessionOpen_ = false;
    bool sessionEstablished_ = false;
    bool networkSeen_ = false;
    bool staleReported_ = false;
    bool staleRejoinUsed_ = false;
    bool dr2PayloadRejected_ = false;
    bool dr3Tried_ = false;
    uint64_t sessionMs_ = 0;
    uint64_t lastNetworkMs_ = 0;
    uint64_t proofReferenceMs_ = 0;
    uint64_t radioHoldUntil_ = 0;
    uint64_t linkHoldUntil_ = 0;
    uint64_t nextSlot_ = 0;
    uint64_t busyRetryAt_ = 0;
    int rx2Delay_ = -1;
    int dataRate_ = -1;
    RakSample sample_{};
};
