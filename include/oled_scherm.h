#ifndef OLED_SCHERM_H
#define OLED_SCHERM_H

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// Ingebouwd OLED-scherm van de TTGO LoRa32 (SSD1306, 128x64, I2C).
// Deze pinnen zijn de vaste I2C-aansluitingen van het ingebouwde scherm.
constexpr int OLED_BREEDTE = 128;
constexpr int OLED_HOOGTE = 64;
constexpr int OLED_RESET_PIN = -1;
constexpr uint8_t OLED_ADRES = 0x3C;
constexpr int OLED_SDA_PIN = 21;
constexpr int OLED_SCL_PIN = 22;

static Adafruit_SSD1306 oledScherm(OLED_BREEDTE, OLED_HOOGTE, &Wire, OLED_RESET_PIN);
static bool oledBeschikbaar = false;
static unsigned long oledLaatsteUpdate = 0;

inline void initialiseerOledScherm() {
    Wire.begin(OLED_SDA_PIN, OLED_SCL_PIN);
    oledBeschikbaar = oledScherm.begin(SSD1306_SWITCHCAPVCC, OLED_ADRES);

    if (!oledBeschikbaar) {
        Serial.println("OLED niet gevonden op I2C-adres 0x3C.");
        return;
    }

    // Start met een leeg scherm; alleen de countdown wordt later getoond.
    oledScherm.clearDisplay();
    oledScherm.display();
    Serial.println("Ingebouwd OLED-scherm gestart.");
}

// Wordt niet-blokkerend aangeroepen vanuit loop().
// resterendSeconden is 0 wanneer er geen actieve cyclus is.
inline void werkOledSchermBij(const char* fase,
                              const char* toestandA,
                              const char* toestandB,
                              unsigned long resterendSeconden,
                              bool toonAfteller,
                              bool foutActief) {
    if (!oledBeschikbaar || millis() - oledLaatsteUpdate < 150) {
        return;
    }
    oledLaatsteUpdate = millis();

    oledScherm.clearDisplay();

    // Bij een fout tonen we ERROR groot in het midden.
    if (foutActief) {
        oledScherm.setTextColor(SSD1306_WHITE);
        oledScherm.setTextSize(3);

        int16_t x1, y1;
        uint16_t tekstBreedte, tekstHoogte;

        oledScherm.getTextBounds("ERROR", 0, 0, &x1, &y1,
                                &tekstBreedte, &tekstHoogte);

        int16_t x = (OLED_BREEDTE - tekstBreedte) / 2;
        int16_t y = (OLED_HOOGTE - tekstHoogte) / 2;

        oledScherm.setCursor(x, y);
        oledScherm.print("ERROR");
    }
    // Tijdens een actieve cyclus tonen we de volledige resterende tijd.
    else if (toonAfteller) {
        if (resterendSeconden > 999) resterendSeconden = 999;

        char tellerTekst[4];
        snprintf(tellerTekst, sizeof(tellerTekst), "%lu",
                 static_cast<unsigned long>(resterendSeconden));

        oledScherm.setTextColor(SSD1306_WHITE);
        oledScherm.setTextSize(5);
        int16_t x1, y1;
        uint16_t tekstBreedte, tekstHoogte;
        oledScherm.getTextBounds(tellerTekst, 0, 0, &x1, &y1,
                                 &tekstBreedte, &tekstHoogte);
        int16_t x = (OLED_BREEDTE - tekstBreedte) / 2;
        int16_t y = (OLED_HOOGTE - tekstHoogte) / 2;
        oledScherm.setCursor(x, y);
        oledScherm.print(tellerTekst);
    }
    oledScherm.display();
}

#endif