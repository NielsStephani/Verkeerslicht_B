#pragma once
#include <stdint.h>

// Zelfde binaire protocol en veldvolgorde als het aangeleverde project van A.
constexpr uint16_t LORA_MAGIC = 0xA125;
constexpr uint16_t LORA_NETWERK_ID = 0xA731;
constexpr uint8_t PROTOCOL_VERSIE = 3;

enum BerichtType : uint8_t {
    BERICHT_STATUS = 1, BERICHT_ACK = 2,
    BERICHT_HEARTBEAT = 3, BERICHT_ERROR = 4
};
enum RemoteToestand : uint8_t {
    REMOTE_ROOD = 0, REMOTE_GEEL = 1,
    REMOTE_GROEN = 2, REMOTE_ERROR = 3
};
struct __attribute__((packed)) LoRaBericht {
    uint16_t magic;
    uint16_t netwerkId;
    uint8_t versie;
    uint8_t type;
    uint8_t toestand;
    uint16_t volgnummer;
    uint16_t bevestigdVolgnummer;
    uint32_t resterendMs;
};
static_assert(sizeof(LoRaBericht) == 15, "A en B moeten hetzelfde pakketformaat gebruiken");

inline bool geldigLoRaBericht(const LoRaBericht& b) {
    return b.magic == LORA_MAGIC && b.netwerkId == LORA_NETWERK_ID &&
           b.versie == PROTOCOL_VERSIE && b.toestand <= REMOTE_ERROR;
}
inline LoRaBericht maakLoRaBericht(uint8_t type, RemoteToestand toestand,
                                  uint16_t nr, uint16_t ack = 0) {
    return {LORA_MAGIC, LORA_NETWERK_ID, PROTOCOL_VERSIE, type,
        static_cast<uint8_t>(toestand), nr, ack, 0};
}
