#include <Arduino.h>
#include <WiFi.h>
#include <SPI.h>
#include <LoRa.h>
#include <WebServer.h>
#include <Preferences.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <math.h>
#include <stdlib.h>
#include "config.h"
#include "veiligheidslogica.h"
#include "uitgangsbewaking.h"
#include "oled_scherm.h"

SlaveRegelaar regelaar;
Uitgangsbewaking lampbewaking;
bool lampbewakingGestart = false;
LoRaConfig loraConfig;
WebServer server(80);
bool loraBeschikbaar = false, radioGestart = false;
bool zenden = false, antwoordKlaar = false;
LoRaBericht teVerzenden = {};
uint32_t antwoordVanaf = 0, zendStart = 0, laatsteRadioPoging = 0, laatsteOled = 0;
int laatsteRssi = 0;
bool heeftRssi = false;

bool heeftAfteltijd = false;
bool wachtOpAftelStart = false;

RemoteToestand aftelToestand = REMOTE_ERROR;

uint32_t aftelResterendMs = 0;
uint32_t aftelSinds = 0;

const char* naam(RemoteToestand toestand) {
    switch (toestand) {
        case REMOTE_ROOD: return "ROOD";
        case REMOTE_GEEL: return "GEEL";
        case REMOTE_GROEN: return "GROEN";
        default: return "ERROR";
    }
}

void werkLampenBij() {
    lampbewaking.stelIn(lampbewakingGestart ? regelaar.toestand : REMOTE_ERROR,
                        regelaar.ooitOntvangen, regelaar.laatsteOntvangst);
}

bool geldigeConfig(const LoRaConfig& c) {
    return c.frequentieHz >= 863000000L && c.frequentieHz <= 870000000L &&
           (c.bandbreedteHz == 125000L || c.bandbreedteHz == 250000L) &&
           c.spreadingFactor >= 7 && c.spreadingFactor <= 12 &&
           c.codingRate >= 5 && c.codingRate <= 8 && c.preambleLengte == 8 &&
           c.zendvermogenDbm >= 2 && c.zendvermogenDbm <= 14;
}

void laadInstellingen() {
    Preferences opslag;
    if (!opslag.begin("verkeerslichtb", true)) return;
    LoRaConfig opgeslagen;
    const bool compleet = opslag.getBytesLength("radioV1") == sizeof(opgeslagen) &&
                         opslag.getBytes("radioV1", &opgeslagen, sizeof(opgeslagen)) == sizeof(opgeslagen);
    opslag.end();
    if (compleet && geldigeConfig(opgeslagen)) loraConfig = opgeslagen;
}

bool bewaarInstellingen(const LoRaConfig& nieuw) {
    Preferences opslag;
    if (!opslag.begin("verkeerslichtb", false)) return false;
    const bool ok = opslag.putBytes("radioV1", &nieuw, sizeof(nieuw)) == sizeof(nieuw);
    opslag.end();
    return ok;
}

// Bovengrens voor de zendtijd, afgeleid van de ingestelde LoRa-parameters.
uint32_t pakketAirtimeMs() {
    const double symbool = double(uint32_t(1) << loraConfig.spreadingFactor) /
                           loraConfig.bandbreedteHz;
    const int de = symbool > 0.016 ? 1 : 0;
    const double teller = 8.0 * sizeof(LoRaBericht) - 4.0 * loraConfig.spreadingFactor +
                          28 + (loraConfig.crcIngeschakeld ? 16 : 0);
    const double groepen = ceil(teller / (4.0 * (loraConfig.spreadingFactor - 2 * de)));
    const double payload = 8 + fmax(0.0, groepen * loraConfig.codingRate);
    return uint32_t(ceil((loraConfig.preambleLengte + 4.25 + payload) * symbool * 1000));
}

bool pasRadioToe(const LoRaConfig& c) {
    // Dit wordt alleen uitgevoerd terwijl de uitgangen veilig in ERROR staan.
    antwoordKlaar = zenden = false;
    if (radioGestart) LoRa.end();
    radioGestart = false;
    LoRa.setPins(LORA_SS, LORA_RESET, LORA_DIO0);
    if (!LoRa.begin(c.frequentieHz)) return false;
    radioGestart = true;
    LoRa.setSignalBandwidth(c.bandbreedteHz);
    LoRa.setSpreadingFactor(c.spreadingFactor);
    LoRa.setCodingRate4(c.codingRate);
    LoRa.setPreambleLength(c.preambleLengte);
    LoRa.setTxPower(c.zendvermogenDbm);
    LoRa.setSyncWord(0x12); // Standaard van de bibliotheek, gelijk aan A.
    if (c.crcIngeschakeld) LoRa.enableCrc(); else LoRa.disableCrc();
    LoRa.receive();
    return true;
}

void planAntwoord(const LoRaBericht& antwoord) {
    teVerzenden = antwoord;
    antwoordKlaar = true;
    // A moet na zijn verzending eerst weer naar ontvangst kunnen schakelen.
    antwoordVanaf = millis() + ACK_OMKEER_MS;
}

void verwerkRadio() {
    if (!loraBeschikbaar) return;
    if (zenden) {
        // beginPacket() is de publieke busy-controle van LoRa 0.8.0. Bij voltooid
        // zenden wordt een lege buffer voorbereid; receive() schakelt meteen terug
        // naar RX. Er wordt hier GEEN extra endPacket() of leeg pakket verstuurd.
        if (LoRa.beginPacket() != 1) {
            if (uint32_t(millis() - zendStart) > pakketAirtimeMs() + 500) {
                LoRa.idle();
                zenden = false;
                loraBeschikbaar = false;
                regelaar.forceerFout(millis());
                Serial.println("FOUT: LoRa-zender reageert niet; uitgangen naar ERROR.");
            }
            return;
        }
        zenden = false;
        LoRa.receive();
    }

    const int aantal = LoRa.parsePacket();
    if (aantal) {
        LoRaBericht ontvangen = {};
        bool compleet = aantal == int(sizeof(ontvangen));
        if (compleet) {
            auto* bytes = reinterpret_cast<uint8_t*>(&ontvangen);
            for (size_t i = 0; i < sizeof(ontvangen); ++i) {
                const int b = LoRa.read();
                if (b < 0) { compleet = false; break; }
                bytes[i] = uint8_t(b);
            }
        }
        while (LoRa.available()) LoRa.read();
        const int rssi = LoRa.packetRssi();
        LoRa.receive();
        if (compleet) 
        {
            LoRaBericht antwoord;
            if (!lampbewakingGestart) return;
            const uint32_t nu = millis();

            const bool nieuwNummer =
            !regelaar.ooitOntvangen ||
            ontvangen.volgnummer != regelaar.laatsteVolgnummer;

            const bool antwoordNodig = regelaar.ontvang(ontvangen, nu, antwoord);

        if (nieuwNummer && geldigLoRaBericht(ontvangen) && (ontvangen.type == BERICHT_STATUS || ontvangen.type == BERICHT_HEARTBEAT) &&
            regelaar.ooitOntvangen && regelaar.laatsteVolgnummer == ontvangen.volgnummer && regelaar.laatsteOntvangst == nu) 
        {
            aftelToestand = static_cast<RemoteToestand>(ontvangen.toestand);
            heeftAfteltijd = regelaar.toestand != REMOTE_ERROR && (aftelToestand == REMOTE_ROOD || aftelToestand == REMOTE_GROEN);
            aftelResterendMs = ontvangen.resterendMs;
            aftelSinds = nu;

            wachtOpAftelStart = heeftAfteltijd && regelaar.toestand != aftelToestand;
        }

if (antwoordNodig) {
                laatsteRssi = rssi;
                heeftRssi = true;
                // Uitgangen toepassen VOOR de werkelijke toestand wordt bevestigd.
                werkLampenBij();
                planAntwoord(antwoord);
                Serial.printf("RX nr=%u doel=%s -> werkelijk=%s, antwoord=%s\n",
                    ontvangen.volgnummer, naam(static_cast<RemoteToestand>(ontvangen.toestand)),
                    naam(regelaar.toestand), antwoord.type == BERICHT_ACK ? "ACK" : "ERROR");
            }
        }
    }

    if (antwoordKlaar && int32_t(millis() - antwoordVanaf) >= 0) {
        if (LoRa.beginPacket() != 1) return;
        const bool volledig = LoRa.write(reinterpret_cast<const uint8_t*>(&teVerzenden),
                                         sizeof(teVerzenden)) == sizeof(teVerzenden);
        antwoordKlaar = false;
        if (!volledig || LoRa.endPacket(true) != 1) {
            LoRa.idle();
            LoRa.receive();
            regelaar.forceerFout(millis());
            return;
        }
        zenden = true;
        zendStart = millis();
    }
}

void toonStatus() {
    String json = "{\"toestand\":\"" + String(naam(regelaar.toestand)) + "\",\"verbonden\":";
    json += regelaar.verbonden(millis()) ? "true" : "false";
    json += ",\"radio\":";
    json += loraBeschikbaar ? "true" : "false";
    json += ",\"ontvangstLeeftijdMs\":";
    json += regelaar.ooitOntvangen ? String(uint32_t(millis() - regelaar.laatsteOntvangst)) : "null";
    json += ",\"rssi\":" + (heeftRssi ? String(laatsteRssi) : String("null"));
    json += ",\"volgnummer\":" + String(regelaar.laatsteVolgnummer) + "}";
    server.sendHeader("Cache-Control", "no-store");
    server.send(200, "application/json", json);
}

void toonPagina() {
    String html = R"HTML(<!doctype html><html lang="nl"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Verkeerslicht B</title>
<style>body{font-family:Arial,sans-serif;background:#edf1f7;color:#172033;max-width:780px;margin:32px auto;padding:0 20px}
section{background:white;border-radius:14px;padding:24px;margin:20px 0}h1{margin-bottom:8px}p{line-height:1.55}
.grid{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:16px}label{display:flex;flex-direction:column;gap:7px}
input,select,button{font:inherit;padding:10px;border:1px solid #acb7c8;border-radius:7px;min-width:0}
button{background:#172033;color:white;cursor:pointer;margin-top:18px}.check{flex-direction:row;margin-top:20px}
#licht{font-size:30px;font-weight:bold}small{color:#52627a}@media(max-width:550px){.grid{grid-template-columns:1fr}}</style></head>
<body><h1>Verkeerslicht B</h1><p>Volgt de opdrachten van verkeerslicht A via LoRa.</p>
<section><div id="licht">Status ophalen...</div><p id="verbinding"></p><small id="ontvangst"></small></section>
<section><h2>Radioverbinding</h2><p>Neem dezelfde frequentie, bandbreedte, spreading factor, coding rate,
preamble en CRC over als bij A. De groentijden en ontruimingstijd stel je in op de webpagina van A.</p>
<form action="/lora-opslaan" method="post"><div class="grid">
)HTML";
    auto veld = [&](const char* label, const char* sleutel, const String& waarde,
                    const char* grenzen) {
        html += "<label>" + String(label) + "<input type='number' required name='" + sleutel +
                "' value='" + waarde + "' " + grenzen + "></label>";
    };
    veld("Frequentie (MHz)", "frequentie", String(loraConfig.frequentieHz / 1000000.0, 6),
         "min='863' max='870' step='0.000001'");
    html += "<label>Bandbreedte (kHz)<select name='bandbreedte'>";
    html += "<option value='125'" + String(loraConfig.bandbreedteHz == 125000 ? " selected" : "") + ">125</option>";
    html += "<option value='250'" + String(loraConfig.bandbreedteHz == 250000 ? " selected" : "") + ">250</option></select></label>";
    veld("Spreading factor", "sf", String(loraConfig.spreadingFactor), "min='7' max='12'");
    veld("Coding rate (4/x)", "cr", String(loraConfig.codingRate), "min='5' max='8'");
    veld("Preamble (symbolen)", "preamble", "8", "min='8' max='8'");
    veld("Zendvermogen B (dBm)", "vermogen", String(loraConfig.zendvermogenDbm), "min='2' max='14'");
    html += "</div><label class='check'><input type='checkbox' name='crc' value='1'";
    if (loraConfig.crcIngeschakeld) html += " checked";
    html += R"HTML(>CRC-controle</label><p>Opslaan onderbreekt de verbinding en zet B in ERROR.
Na herstel starten A en B opnieuw via een bevestigde roodfase.</p><button>Opslaan en toepassen</button></form></section>
<script>async function update(){try{const r=await fetch('/status',{cache:'no-store'});const s=await r.json();
document.getElementById('licht').textContent=s.toestand;
document.getElementById('licht').style.color=({ROOD:'#b91c1c',GEEL:'#946200',GROEN:'#15803d',ERROR:'#b91c1c'})[s.toestand];
document.getElementById('verbinding').textContent=!s.radio?'Radio niet beschikbaar':s.verbonden?'Berichten van A ontvangen':'Geen geldige communicatie met A';
document.getElementById('ontvangst').textContent=s.ontvangstLeeftijdMs===null?'Nog geen geldig bericht ontvangen':
'Laatste ontvangst: '+(s.ontvangstLeeftijdMs/1000).toFixed(1)+' s geleden'+(s.rssi===null?'':' — RSSI '+s.rssi+' dBm');
}catch(e){document.getElementById('verbinding').textContent='Webverbinding onderbroken';}}update();setInterval(update,1000);</script>
</body></html>)HTML";
    server.send(200, "text/html; charset=utf-8", html);
}

bool leesGetal(const char* sleutel, double& waarde) {
    if (!server.hasArg(sleutel)) return false;
    const String tekst = server.arg(sleutel);
    char* einde;
    waarde = strtod(tekst.c_str(), &einde);
    return einde != tekst.c_str() && *einde == '\0' && isfinite(waarde);
}

void slaRadioOp() {
    double frequentie, bw, sf, cr, pre, power;
    if (!leesGetal("frequentie", frequentie) || !leesGetal("bandbreedte", bw) ||
        !leesGetal("sf", sf) || !leesGetal("cr", cr) ||
        !leesGetal("preamble", pre) || !leesGetal("vermogen", power) ||
        frequentie < 863 || frequentie > 870 || (bw != 125 && bw != 250) ||
        sf < 7 || sf > 12 || floor(sf) != sf || cr < 5 || cr > 8 || floor(cr) != cr ||
        pre != 8 || power < 2 || power > 14 || floor(power) != power) {
        server.send(400, "text/plain; charset=utf-8", "Ongeldige radio-instellingen.");
        return;
    }
    LoRaConfig nieuw;
    nieuw.frequentieHz = lround(frequentie * 1000000.0);
    nieuw.bandbreedteHz = long(bw * 1000);
    nieuw.spreadingFactor = uint8_t(sf);
    nieuw.codingRate = uint8_t(cr);
    nieuw.preambleLengte = uint16_t(pre);
    nieuw.zendvermogenDbm = uint8_t(power);
    nieuw.crcIngeschakeld = server.hasArg("crc");

    regelaar.reset(millis());
    werkLampenBij();
    const LoRaConfig oud = loraConfig;
    if (!pasRadioToe(nieuw)) {
        loraBeschikbaar = pasRadioToe(oud);
        server.send(500, "text/plain; charset=utf-8", "Radio kon niet starten. Vorige instellingen hersteld.");
        return;
    }
    if (!bewaarInstellingen(nieuw)) {
        loraBeschikbaar = pasRadioToe(oud);
        server.send(500, "text/plain; charset=utf-8", "Opslaan mislukt. Vorige instellingen hersteld.");
        return;
    }
    loraConfig = nieuw;
    loraBeschikbaar = true;
    server.send(200, "text/html; charset=utf-8",
        "<!doctype html><html lang='nl'><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'>"
        "<title>Opgeslagen</title><body style='font-family:Arial;padding:30px'><h1>Radio-instellingen opgeslagen</h1>"
        "<p>B wacht op een veilige herstart via A. Controleer of A dezelfde radio-instellingen gebruikt.</p><a href='/'>Terug</a></body></html>");
}

void werkOledBij() {
    const uint32_t nu = millis();

    const bool fout =
        !loraBeschikbaar ||
        regelaar.toestand == REMOTE_ERROR;

    unsigned long seconden = 0;
    bool toonAfteller = false;

    if (fout) {
        heeftAfteltijd = false;
        wachtOpAftelStart = false;
    }
    else if (heeftAfteltijd &&
             regelaar.toestand == aftelToestand) {

        if (wachtOpAftelStart) {
            aftelSinds = regelaar.toestandSinds;
            wachtOpAftelStart = false;
        }

        const uint32_t verstreken =
            uint32_t(nu - aftelSinds);

        const uint32_t over =
            verstreken < aftelResterendMs
                ? aftelResterendMs - verstreken
                : 0;

        seconden = (over + 999UL) / 1000UL;
        toonAfteller = true;
    }

    werkOledSchermBij(
        "",
        "",
        naam(regelaar.toestand),
        seconden,
        toonAfteller,
        fout
    );
}

void setup() {
    // Rood veilig aanzetten voordat de radio, WiFi of het scherm starten.
    lampbewakingGestart = lampbewaking.begin(LED_ROOD, LED_GEEL, LED_GROEN,
                                             LED_ACTIEF_HOOG, ERROR_KNIPPER_INTERVAL);
    regelaar.reset(millis());
    Serial.begin(115200);
    Serial.println("\nVERKEERSLICHT B - LoRa slave, protocol v2");
    laadInstellingen();
    SPI.begin(PIN_LORA_SCK, PIN_LORA_MISO, PIN_LORA_MOSI, LORA_SS);
    loraBeschikbaar = pasRadioToe(loraConfig);
    laatsteRadioPoging = millis();

    if (OLED_GEBRUIKEN) 
    {
        initialiseerOledScherm();
    }

    WiFi.mode(WIFI_AP);
    WiFi.softAP(WIFI_NAAM, WIFI_WACHTWOORD);
    server.on("/", HTTP_GET, toonPagina);
    server.on("/status", HTTP_GET, toonStatus);
    server.on("/lora-opslaan", HTTP_POST, slaRadioOp);
    server.on("/favicon.ico", HTTP_GET, [] { server.send(204, "text/plain", ""); });
    server.begin();
    Serial.printf("WiFi: %s | browser: http://192.168.4.1 | wachtwoord: %s\n",
                  WIFI_NAAM, WIFI_WACHTWOORD);
    Serial.printf("Radio: %ld Hz, BW %ld Hz, SF %u, CR 4/%u, CRC %s\n",
        loraConfig.frequentieHz, loraConfig.bandbreedteHz, loraConfig.spreadingFactor,
        loraConfig.codingRate, loraConfig.crcIngeschakeld ? "aan" : "uit");
}

void loop() {
    LoRaBericht antwoord;
    if (regelaar.werkBij(millis(), antwoord)) planAntwoord(antwoord);
    werkLampenBij();
    verwerkRadio();
    werkLampenBij();
    server.handleClient();
    if (!loraBeschikbaar && uint32_t(millis() - laatsteRadioPoging) >= RADIO_HERPROBEER_MS) {
        laatsteRadioPoging = millis();
        regelaar.reset(millis());
        werkLampenBij();
        loraBeschikbaar = pasRadioToe(loraConfig);
    }
    werkOledBij();
}
