#pragma once
#include "communicatie_protocol.h"

// Deze logica heeft geen Arduino-afhankelijkheden en wordt ook op de pc getest.
constexpr uint32_t VEILIG_TIMEOUT_MS = 7000;
constexpr uint32_t VEILIG_GEEL_MS = 3000;

class SlaveRegelaar {
public:
    RemoteToestand toestand = REMOTE_ERROR;
    bool roodBevestigd = false;
    bool ooitOntvangen = false;
    uint32_t laatsteOntvangst = 0;
    uint32_t toestandSinds = 0;
    uint16_t laatsteVolgnummer = 0;

    void reset(uint32_t nu) {
        toestand = REMOTE_ERROR;
        roodBevestigd = false;
        ooitOntvangen = false;
        heeftVolgnummer_ = false;
        roodInAfwachting_ = false;
        toestandSinds = nu;
    }

    bool verbonden(uint32_t nu) const {
        return ooitOntvangen && uint32_t(nu - laatsteOntvangst) < VEILIG_TIMEOUT_MS;
    }

    void forceerFout(uint32_t nu) {
        wijzig(REMOTE_ERROR, nu);
        roodBevestigd = false;
        roodInAfwachting_ = false;
    }

    // true: antwoord bevat een ACK of foutmelding die verzonden mag worden.
    bool ontvang(const LoRaBericht& b, uint32_t nu, LoRaBericht& antwoord) {
        if (!geldigLoRaBericht(b) ||
            (b.type != BERICHT_STATUS && b.type != BERICHT_HEARTBEAT &&
             b.type != BERICHT_ERROR) ||
            (b.type == BERICHT_ERROR && b.toestand != REMOTE_ERROR)) return false;

        // Controleer de deadline VOOR een nieuw pakket eventueel de timer ververst.
        if (ooitOntvangen && !verbonden(nu)) forceerFout(nu);

        const auto doel = static_cast<RemoteToestand>(b.toestand);
        const bool zelfde = heeftVolgnummer_ && b.volgnummer == laatsteVolgnummer;
        const uint16_t verschil = uint16_t(b.volgnummer - laatsteVolgnummer);
        const bool nieuwer = !heeftVolgnummer_ || (verschil != 0 && verschil < 0x8000);
        // A kan na een reset weer bij volgnummer 1 beginnen. Alleen een expliciete
        // ROOD-opdracht mag daarom de volgnummerreeks opnieuw synchroniseren.
        const bool veiligeReset = b.type == BERICHT_STATUS && doel == REMOTE_ROOD;

        if (zelfde) {
            if (b.type != laatsteType_ || b.toestand != laatsteDoel_) return false;
            // Een herhaling voert de actie niet opnieuw uit en verlengt de watchdog niet.
            if (roodInAfwachting_) return false;
            return antwoordVoor(b, antwoord);
        }
        if (!nieuwer && !veiligeReset) return false;

        heeftVolgnummer_ = true;
        laatsteVolgnummer = b.volgnummer;
        laatsteType_ = b.type;
        laatsteDoel_ = b.toestand;
        ooitOntvangen = true;
        laatsteOntvangst = nu;

        if (doel == REMOTE_ERROR) {
            forceerFout(nu);
            return antwoordVoor(b, antwoord);
        }

        // Na inschakelen/fout is een HEARTBEAT geen toestemming om te herstarten.
        if (!roodBevestigd && !veiligeReset && !roodInAfwachting_) {
            forceerFout(nu);
            return antwoordVoor(b, antwoord);
        }

        if (doel == REMOTE_ROOD) {
            if (toestand == REMOTE_ERROR && !veiligeReset)
                return antwoordVoor(b, antwoord);
            if (toestand == REMOTE_GROEN) wijzig(REMOTE_GEEL, nu);
            if (toestand == REMOTE_GEEL && uint32_t(nu - toestandSinds) < VEILIG_GEEL_MS) {
                roodInAfwachting_ = true;
                roodOpdracht_ = b;
                return false; // ROOD pas bevestigen nadat de lamp werkelijk rood is.
            }
            wijzig(REMOTE_ROOD, nu);
            roodBevestigd = true;
            roodInAfwachting_ = false;
            return antwoordVoor(b, antwoord);
        }

        if (roodInAfwachting_ ||
            (doel == REMOTE_GROEN && toestand != REMOTE_ROOD && toestand != REMOTE_GROEN) ||
            (doel == REMOTE_GEEL && toestand != REMOTE_GROEN && toestand != REMOTE_GEEL)) {
            forceerFout(nu);
            return antwoordVoor(b, antwoord);
        }
        wijzig(doel, nu);
        return antwoordVoor(b, antwoord);
    }

    bool werkBij(uint32_t nu, LoRaBericht& antwoord) {
        if (ooitOntvangen && !verbonden(nu)) {
            forceerFout(nu);
            return false;
        }
        if (roodInAfwachting_ && uint32_t(nu - toestandSinds) >= VEILIG_GEEL_MS) {
            wijzig(REMOTE_ROOD, nu);
            roodBevestigd = true;
            roodInAfwachting_ = false;
            return antwoordVoor(roodOpdracht_, antwoord);
        }
        return false;
    }

private:
    bool heeftVolgnummer_ = false;
    bool roodInAfwachting_ = false;
    uint8_t laatsteType_ = 0;
    uint8_t laatsteDoel_ = 0;
    LoRaBericht roodOpdracht_ = {};

    void wijzig(RemoteToestand nieuw, uint32_t nu) {
        if (toestand != nieuw) {
            toestand = nieuw;
            toestandSinds = nu;
        }
    }
    bool antwoordVoor(const LoRaBericht& b, LoRaBericht& antwoord) const {
        const uint8_t type = toestand == static_cast<RemoteToestand>(b.toestand)
            ? BERICHT_ACK : BERICHT_ERROR;
        antwoord = maakLoRaBericht(type, toestand, 0, b.volgnummer);
        return true;
    }
};

enum class VeiligeFase : uint8_t {
    OPSTART_ROOD, A_GROEN, A_GEEL, BEIDE_ROOD_1, B_GROEN, B_GEEL, BEIDE_ROOD_2
};

class MasterCyclus {
public:
    RemoteToestand a = REMOTE_ROOD;
    RemoteToestand b = REMOTE_ROOD;
    VeiligeFase fase = VeiligeFase::OPSTART_ROOD;
    bool actief = false;
    bool wachtOpRoodOfToestand = false;
    uint32_t faseStart = 0;
    uint16_t groenA = 30, groenB = 30, ontruiming = 5;

    void start(uint32_t nu) {
        actief = true;
        zetFase(VeiligeFase::OPSTART_ROOD, nu);
    }
    void fout(uint32_t nu) {
        actief = false;
        wachtOpRoodOfToestand = false;
        a = b = REMOTE_ERROR;
        faseStart = nu;
    }
    bool bevestig(RemoteToestand werkelijkB, uint32_t nu) {
        if (!actief || !wachtOpRoodOfToestand || werkelijkB != b) return false;
        wachtOpRoodOfToestand = false;
        faseStart = nu; // Ontruiming begint dus NA de echte roodbevestiging.
        if (fase == VeiligeFase::A_GROEN) a = REMOTE_GROEN;
        return true;
    }
    uint32_t duur() const {
        switch (fase) {
            case VeiligeFase::A_GROEN: return uint32_t(groenA) * 1000;
            case VeiligeFase::B_GROEN: return uint32_t(groenB) * 1000;
            case VeiligeFase::A_GEEL:
            case VeiligeFase::B_GEEL: return VEILIG_GEEL_MS;
            default: return uint32_t(ontruiming) * 1000;
        }
    }
    bool werkBij(uint32_t nu) {
        if (!actief || wachtOpRoodOfToestand || uint32_t(nu - faseStart) < duur()) return false;
        auto volgende = static_cast<uint8_t>(fase) + 1;
        if (volgende > static_cast<uint8_t>(VeiligeFase::BEIDE_ROOD_2))
            volgende = static_cast<uint8_t>(VeiligeFase::A_GROEN);
        zetFase(static_cast<VeiligeFase>(volgende), nu);
        return true;
    }
private:
    void zetFase(VeiligeFase nieuw, uint32_t nu) {
        fase = nieuw;
        faseStart = nu;
        wachtOpRoodOfToestand = true;
        a = REMOTE_ROOD; b = REMOTE_ROOD;
        switch (fase) {
            // A groen komt pas bij bevestig(ROOD).
            case VeiligeFase::A_GEEL: a = REMOTE_GEEL; break;
            case VeiligeFase::B_GROEN: b = REMOTE_GROEN; break;
            case VeiligeFase::B_GEEL: b = REMOTE_GEEL; break;
            default: break;
        }
    }
};

// Bewaakt alleen de actuele aanvraag. Een ACK met verkeerde toestand is geen succes.
class MasterBewaking {
public:
    bool gestart = false, ooitAck = false, wacht = false, fout = false;
    uint32_t startTijd = 0, laatsteAck = 0;
    LoRaBericht aanvraag = {};
    uint16_t teller = 0;

    void reset() { gestart = ooitAck = wacht = fout = false; }
    LoRaBericht nieuweAanvraag(uint8_t type, RemoteToestand doel) {
        aanvraag = maakLoRaBericht(type, doel, ++teller);
        wacht = true;
        return aanvraag;
    }
    void verzonden(uint32_t nu) {
        if (!gestart) { gestart = true; startTijd = nu; }
    }
    bool ontvang(const LoRaBericht& b, uint32_t nu) {
        if (!geldigLoRaBericht(b) || !gestart || !wacht ||
            b.bevestigdVolgnummer != aanvraag.volgnummer ||
            (b.type != BERICHT_ACK && b.type != BERICHT_ERROR)) return false;
        // Een ACK op/na de deadline mag de verlopen watchdog niet achteraf wissen.
        controleer(nu);
        if (fout && aanvraag.toestand != REMOTE_ERROR) return false;
        if (b.type == BERICHT_ERROR || b.toestand != aanvraag.toestand) {
            fout = true;
            return false;
        }
        wacht = false;
        ooitAck = true;
        laatsteAck = nu;
        fout = false;
        return true;
    }
    void controleer(uint32_t nu) {
        if (gestart && uint32_t(nu - (ooitAck ? laatsteAck : startTijd)) >= VEILIG_TIMEOUT_MS)
            fout = true;
    }
};
