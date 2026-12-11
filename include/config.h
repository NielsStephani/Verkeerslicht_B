#pragma once
#include <stdint.h>

// Pas hier de EXTERNE LED-aansluitingen aan. Gelijk aan het project van A.
constexpr uint8_t LED_ROOD = 25;
constexpr uint8_t LED_GEEL = 14;
constexpr uint8_t LED_GROEN = 4;
constexpr bool LED_ACTIEF_HOOG = true;

// Vaste aansluitingen op de LilyGO T3 V1.6.1, SX1276.
constexpr uint8_t PIN_LORA_SCK = 5, PIN_LORA_MISO = 19, PIN_LORA_MOSI = 27;
constexpr uint8_t LORA_SS = 18, LORA_RESET = 23, LORA_DIO0 = 26;
constexpr bool OLED_GEBRUIKEN = true;

// Seconden. GEEL en TIMEOUT worden gedeeld met A in veiligheidslogica.h.
constexpr uint32_t ERROR_KNIPPER_INTERVAL = 500; // 0.5s aan, 0.5s uit.
constexpr uint32_t RADIO_HERPROBEER_MS = 3000;
constexpr uint32_t ACK_OMKEER_MS = 30;

constexpr char WIFI_NAAM[] = "Verkeerslicht_4_B";
constexpr char WIFI_WACHTWOORD[] = "verkeer123";

struct LoRaConfig {
    long frequentieHz = 868100000L;
    long bandbreedteHz = 125000L;
    uint8_t spreadingFactor = 7;
    uint8_t codingRate = 5;
    uint16_t preambleLengte = 8;
    uint8_t zendvermogenDbm = 14;
    bool crcIngeschakeld = true;
};

// Deze standaardwaarden komen exact overeen met het aangeleverde project van A.
// Opgeslagen browserinstellingen hebben voorrang op deze standaardwaarden.
