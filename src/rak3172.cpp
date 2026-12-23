#include <Arduino.h>
#include <esp32-hal-log.h>
#include <esp_random.h>
#include <esp_rom_sys.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <freertos/queue.h>
#include <freertos/task.h>

#include <atomic>
#include <cinttypes>
#include <cstdio>
#include <cstring>

#include "RakModem.h"

#if __has_include("secrets.h")
#include "secrets.h"
#endif
#ifndef CAPSTONE_LORAWAN_DEV_EUI
#define CAPSTONE_LORAWAN_DEV_EUI ""
#endif
#ifndef CAPSTONE_LORAWAN_JOIN_EUI
#define CAPSTONE_LORAWAN_JOIN_EUI ""
#endif
#ifndef CAPSTONE_LORAWAN_APP_KEY
#define CAPSTONE_LORAWAN_APP_KEY ""
#endif

namespace
{
constexpr char DEV_EUI[] = CAPSTONE_LORAWAN_DEV_EUI;
constexpr char JOIN_EUI[] = CAPSTONE_LORAWAN_JOIN_EUI;
constexpr char APP_KEY[] = CAPSTONE_LORAWAN_APP_KEY;
constexpr int RAK_RX_PIN = 18;
constexpr int RAK_TX_PIN = 17;
constexpr unsigned long RAK_BAUD = 115200;
constexpr RakSettings SETTINGS{};
constexpr size_t DIAGNOSTIC_RECORDS = 24;

static_assert(SETTINGS.sendIntervalMs > 0, "Set a nonzero uplink interval");
static_assert(SETTINGS.atTimeoutMs > 0 && SETTINGS.atTimeoutMs <= 5000, "Bound the AT response wait");
static_assert(SETTINGS.joinTimeoutMs >= 15000 && SETTINGS.joinTimeoutMs <= 120000, "Bound the join wait");
static_assert(SETTINGS.joinRetryInitialMs > 0 && SETTINGS.joinRetryInitialMs <= SETTINGS.joinRetryMaximumMs,
              "Set a positive initial join backoff and a ceiling at or above it");
static_assert(SETTINGS.txTimeoutMs >= 20000 && SETTINGS.txTimeoutMs <= 240000, "Bound the MAC completion wait");
static_assert(SETTINGS.lateEventGuardMs >= 17000 && SETTINGS.lateEventGuardMs <= 120000, "Bound the late-event guard");

HardwareSerial RAK(1);
TaskHandle_t loraTask = nullptr;
QueueHandle_t uplinkQueue = nullptr;
QueueHandle_t diagnosticQueue = nullptr;
std::atomic<bool> uartError{false};

uint64_t uptimeMs() { return static_cast<uint64_t>(esp_timer_get_time()) / 1000; }

class EspRakIo final : public RakModemIo
{
public:
    uint64_t uptimeMs() const override { return ::uptimeMs(); }
    uint32_t random() override { return esp_random(); }
    int readByte() override { return RAK.read(); }
    bool takeUartError() override { return uartError.exchange(false); }

    bool writeLine(const char *line) override
    {
        char frame[96];
        const int length = std::snprintf(frame, sizeof(frame), "%s\r\n", line);
        return length > 0 && static_cast<size_t>(length) < sizeof(frame) &&
            RAK.write(reinterpret_cast<const uint8_t *>(frame), static_cast<size_t>(length)) ==
                static_cast<size_t>(length);
    }

    void wait(uint32_t ms) override
    {
        const TickType_t ticks = pdMS_TO_TICKS(ms);
        ulTaskNotifyTake(pdTRUE, ticks ? ticks : 1);
    }

    bool takeSample(RakSample &sample) override
    {
        return xQueueReceive(uplinkQueue, &sample, 0) == pdTRUE;
    }

    void diagnostic(const LoRaWanDiagnostic &record) override
    {
        // Use the same console as log_printf with the already formatted buffer.
        esp_rom_printf("%s\n", record.line);
        if (!diagnosticQueue) { return; }
        if (dropped_)
        {
            LoRaWanDiagnostic notice{};
            std::snprintf(notice.line, sizeof(notice.line), "LORA ms=%llu event=sd_queue_dropped count=%" PRIu32,
                          static_cast<unsigned long long>(uptimeMs()), dropped_);
            if (xQueueSend(diagnosticQueue, &notice, 0) == pdTRUE)
            {
                esp_rom_printf("%s\n", notice.line);
                dropped_ = 0;
            }
        }
        if (xQueueSend(diagnosticQueue, &record, 0) != pdTRUE) { ++dropped_; }
    }

private:
    uint32_t dropped_ = 0;
};

void runLoRaWan(void *)
{
    const TaskHandle_t owner = xTaskGetCurrentTaskHandle();
    RAK.onReceive([owner] { xTaskNotifyGive(owner); });
    RAK.onReceiveError([owner](hardwareSerial_error_t)
    {
        uartError.store(true);
        xTaskNotifyGive(owner);
    });

    EspRakIo io;
    RakModem modem(io, SETTINGS, DEV_EUI, JOIN_EUI, APP_KEY);
    modem.logBoot(static_cast<int>(esp_reset_reason()));
    for (;;)
    {
        const uint32_t wait = modem.service();
        if (wait) { io.wait(wait); }
    }
}

bool validHexCredential(const char *value, size_t length)
{
    return std::strlen(value) == length && std::strspn(value, "0123456789ABCDEFabcdef") == length;
}
}

void initializeLoRaWan()
{
    if (!validHexCredential(DEV_EUI, 16) || !validHexCredential(JOIN_EUI, 16) ||
        !validHexCredential(APP_KEY, 32))
    {
        log_printf("Set the LoRaWAN OTAA credentials in include/secrets.h to enable uplinks.\n");
        return;
    }

    uplinkQueue = xQueueCreate(1, sizeof(RakSample));
    if (!uplinkQueue)
    {
        log_printf("LoRaWAN uplink queue allocation failed.\n");
        return;
    }
    const size_t rxBuffer = RAK.setRxBufferSize(2048);
    RAK.begin(RAK_BAUD, SERIAL_8N1, RAK_RX_PIN, RAK_TX_PIN);
    if (!RAK)
    {
        log_printf("LORA event=uart_open result=driver_unavailable uart=1 rx=%d tx=%d baud=%lu\n",
                   RAK_RX_PIN, RAK_TX_PIN, RAK_BAUD);
        vQueueDelete(uplinkQueue);
        uplinkQueue = nullptr;
        return;
    }
    log_printf("LORA event=uart_open result=ready uart=1 rx=%d tx=%d baud=%lu rx_buffer=%u\n",
               RAK_RX_PIN, RAK_TX_PIN, RAK_BAUD, static_cast<unsigned>(rxBuffer));
    diagnosticQueue = xQueueCreate(DIAGNOSTIC_RECORDS, sizeof(LoRaWanDiagnostic));
    if (!diagnosticQueue) { log_printf("LoRaWAN diagnostics are available on serial. SD queue allocation failed.\n"); }
    if (xTaskCreate(runLoRaWan, "lorawan", 6144, nullptr, 1, &loraTask) != pdPASS)
    {
        RAK.end();
        vQueueDelete(uplinkQueue);
        if (diagnosticQueue) { vQueueDelete(diagnosticQueue); }
        uplinkQueue = diagnosticQueue = nullptr;
        log_printf("LoRaWAN task could not start.\n");
    }
}

void queueLoRaWanPayload(const LoRaWanPayload &payload)
{
    if (uplinkQueue)
    {
        const RakSample sample{payload, uptimeMs()};
        xQueueOverwrite(uplinkQueue, &sample);
        xTaskNotifyGive(loraTask);
    }
}

bool takeLoRaWanDiagnostic(LoRaWanDiagnostic &record)
{
    return diagnosticQueue && xQueueReceive(diagnosticQueue, &record, 0) == pdTRUE;
}
