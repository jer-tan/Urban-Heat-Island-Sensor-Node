#pragma once

#include <array>
#include <cstdint>

using LoRaWanPayload = std::array<uint8_t, 36>;

struct LoRaWanDiagnostic
{
    char line[256];
};

void initializeLoRaWan();
void queueLoRaWanPayload(const LoRaWanPayload &payload);
bool takeLoRaWanDiagnostic(LoRaWanDiagnostic &record);
