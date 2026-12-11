#pragma once
#include <Arduino.h>
#include <driver/gpio.h>
#include "veiligheidslogica.h"

// Een browserclient mag de veiligheidsdeadline niet ophouden. Deze aparte taak
// controleert daarom de uitgangen elke 20 ms, onafhankelijk van handleClient().
// Er wordt hier geen radio, OLED, NVS of webserver aangeroepen.
class Uitgangsbewaking {
public:
    bool begin(uint8_t rood, uint8_t geel, uint8_t groen, bool actiefHoog = true,
               uint32_t knipperMs = 1000) {
        rood_ = gpio_num_t(rood); geel_ = gpio_num_t(geel); groen_ = gpio_num_t(groen);
        actiefHoog_ = actiefHoog;
        knipperMs_ = knipperMs ? knipperMs : 500;
        schrijf(groen_, false);
        pinMode(groen, OUTPUT);

        schrijf(rood_, true);
        pinMode(rood, OUTPUT);

        schrijf(geel_, false);
        pinMode(geel, OUTPUT);
        return xTaskCreatePinnedToCore(taakStart, "lampbewaking", 3072, this, 3,
                                       nullptr, 1) == pdPASS;
    }
    void stelIn(RemoteToestand toestand, bool bewaken, uint32_t laatsteContact) {
        portENTER_CRITICAL(&slot_);
        gewenst_ = toestand;
        bewaken_ = bewaken;
        laatsteContact_ = laatsteContact;
        schrijfUitgangen(millis());
        portEXIT_CRITICAL(&slot_);
    }
private:
    portMUX_TYPE slot_ = portMUX_INITIALIZER_UNLOCKED;
    gpio_num_t rood_ = GPIO_NUM_25, geel_ = GPIO_NUM_14, groen_ = GPIO_NUM_4;
    bool actiefHoog_ = true, bewaken_ = false;
    RemoteToestand gewenst_ = REMOTE_ERROR, werkelijk_ = REMOTE_ERROR;
    uint32_t laatsteContact_ = 0, veranderd_ = 0, knipperMs_ = 1000;
    void schrijf(gpio_num_t pin, bool aan) {
        gpio_set_level(pin, aan == actiefHoog_ ? 1 : 0);
    }
    void schrijfUitgangen(uint32_t nu) {
        auto t = gewenst_;
        if (bewaken_ && uint32_t(nu - laatsteContact_) >= VEILIG_TIMEOUT_MS)
            t = REMOTE_ERROR;
        if (t != werkelijk_) { werkelijk_ = t; veranderd_ = nu; }
        if (t != REMOTE_GROEN) schrijf(groen_, false);
        schrijf(rood_, t == REMOTE_ROOD || t == REMOTE_ERROR);
        schrijf(geel_, t == REMOTE_GEEL ||
                (t == REMOTE_ERROR && ((uint32_t(nu - veranderd_) / knipperMs_) % 2 == 0)));
        if (t == REMOTE_GROEN) schrijf(groen_, true);
    }
    static void taakStart(void* argument) {
        auto& zelf = *static_cast<Uitgangsbewaking*>(argument);
        TickType_t laatst = xTaskGetTickCount();
        for (;;) {
            portENTER_CRITICAL(&zelf.slot_);
            zelf.schrijfUitgangen(millis());
            portEXIT_CRITICAL(&zelf.slot_);
            vTaskDelayUntil(&laatst, pdMS_TO_TICKS(20));
        }
    }
};
