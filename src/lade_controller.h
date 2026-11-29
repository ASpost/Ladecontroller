#ifndef LADE_CONTROLLER_H
#define LADE_CONTROLLER_H

#include <Arduino.h>

// Pins an deinen ESP32 Super Mini anpassen
#define PIN_PWM_MOSFET      4
#define PIN_ADC_VOR_R       0
#define PIN_ADC_AKKU        1
#define PIN_LED_ROT         2
#define PIN_LED_GELB        3
#define PIN_LED_GRUEN       5

// Schaltungs- und Regelparameter
constexpr float SHUNT_OHM             = 2.7f;
constexpr float TEILER_FAKTOR         = 3.0f;   // Spannungsteiler 1:3
constexpr float U_BEGRENZUNG_EIN_V    = 6.80f;  // Ab 6,80 V -> 400 mA Begrenzung
constexpr float U_VOLL_EIN_V          = 7.20f;  // Ab 7,20 V -> Akku voll (50 mA)
constexpr float HYSTERESE_V           = 0.15f;  // Hysterese fuer Rueckfallschwellen

constexpr float U_BEGRENZUNG_AUS_V    = U_BEGRENZUNG_EIN_V - HYSTERESE_V; // 6,65 V
constexpr float U_VOLL_AUS_V          = U_VOLL_EIN_V - HYSTERESE_V;       // 7,05 V

constexpr float I_MAX_A               = 1.50f;  // Voller Ladestrom: 1,5 A
constexpr float I_BEGRENZT_A          = 0.40f;  // Begrenzter Strom: 400 mA
constexpr float I_ERHALTUNG_A         = 0.05f;  // Erhaltungsladung: 50 mA

// PWM-Konfiguration (ESP32 LEDC Core v2.x)
constexpr uint8_t  PWM_CHANNEL        = 0;
constexpr uint32_t PWM_FREQ_HZ        = 20000;
constexpr uint8_t  PWM_RES_BITS       = 8;
constexpr int      PWM_MAX_DUTY       = 255;

// Zeitintervalle (ms)
constexpr uint32_t INTERVAL_MESSEN_MS = 100;
constexpr uint32_t INTERVAL_REGELN_MS = 150;
constexpr uint32_t MIN_ZUSTAND_MS     = 1000;
constexpr uint8_t  ADC_SAMPLES        = 8;

class LadeController {
public:
    enum class LadeZustand {
        VOLL_LADEN,
        REDUZIERT_LADEN,
        AKKU_VOLL
    };

    void begin() {
        pinMode(PIN_LED_ROT, OUTPUT);
        pinMode(PIN_LED_GELB, OUTPUT);
        pinMode(PIN_LED_GRUEN, OUTPUT);

        analogReadResolution(12);
        analogSetAttenuation(ADC_11db);

        ledcSetup(PWM_CHANNEL, PWM_FREQ_HZ, PWM_RES_BITS);
        ledcAttachPin(PIN_PWM_MOSFET, PWM_CHANNEL);
        pwmDuty = 0;
        ledcWrite(PWM_CHANNEL, pwmDuty);

        zustand = LadeZustand::VOLL_LADEN;
        lastZustandWechselMs = millis();
        updateLeds();
    }

    void update() {
        const uint32_t now = millis();

        if (now - lastMessungMs >= INTERVAL_MESSEN_MS) {
            lastMessungMs = now;
            messen();
        }

        if (now - lastRegelungMs >= INTERVAL_REGELN_MS) {
            lastRegelungMs = now;
            zustandBestimmen(now);
            stromRegeln();
            updateLeds();
        }
    }

    float getSpannungVorR() const { return uVorR; }
    float getSpannungAkku() const { return uAkku; }
    float getStromAmpere() const { return stromA; }
    int   getPwmDuty() const { return pwmDuty; }
    LadeZustand getZustand() const { return zustand; }

private:
    float uVorR = 0.0f;
    float uAkku = 0.0f;
    float stromA = 0.0f;
    int   pwmDuty = 0;
    LadeZustand zustand = LadeZustand::VOLL_LADEN;

    uint32_t lastMessungMs = 0;
    uint32_t lastRegelungMs = 0;
    uint32_t lastZustandWechselMs = 0;

    float leseSpannungV(int pin) const {
        uint32_t sumMv = 0;
        for (uint8_t i = 0; i < ADC_SAMPLES; ++i) {
            sumMv += analogReadMilliVolts(pin);
        }
        const float avgVoltPin = (sumMv / static_cast<float>(ADC_SAMPLES)) / 1000.0f;
        return avgVoltPin * TEILER_FAKTOR;
    }

    void messen() {
        uVorR = leseSpannungV(PIN_ADC_VOR_R);
        uAkku = leseSpannungV(PIN_ADC_AKKU);
        stromA = (uVorR - uAkku) / SHUNT_OHM;
    }

    void setzeZustand(LadeZustand neuerZustand, uint32_t now) {
        if (neuerZustand != zustand) {
            zustand = neuerZustand;
            lastZustandWechselMs = now;
        }
    }

    void zustandBestimmen(uint32_t now) {
        if (now - lastZustandWechselMs < MIN_ZUSTAND_MS) {
            return;
        }

        switch (zustand) {
            case LadeZustand::VOLL_LADEN:
                if (uAkku >= U_VOLL_EIN_V) {
                    setzeZustand(LadeZustand::AKKU_VOLL, now);
                } else if (uAkku >= U_BEGRENZUNG_EIN_V) {
                    setzeZustand(LadeZustand::REDUZIERT_LADEN, now);
                }
                break;

            case LadeZustand::REDUZIERT_LADEN:
                if (uAkku >= U_VOLL_EIN_V) {
                    setzeZustand(LadeZustand::AKKU_VOLL, now);
                } else if (uAkku < U_BEGRENZUNG_AUS_V) {
                    setzeZustand(LadeZustand::VOLL_LADEN, now);
                }
                break;

            case LadeZustand::AKKU_VOLL:
                if (uAkku < U_VOLL_AUS_V) {
                    if (uAkku >= U_BEGRENZUNG_EIN_V) {
                        setzeZustand(LadeZustand::REDUZIERT_LADEN, now);
                    } else {
                        setzeZustand(LadeZustand::VOLL_LADEN, now);
                    }
                }
                break;
        }
    }

    float zielStromAmpere() const {
        switch (zustand) {
            case LadeZustand::AKKU_VOLL:
                return I_ERHALTUNG_A;
            case LadeZustand::REDUZIERT_LADEN:
                return I_BEGRENZT_A;
            case LadeZustand::VOLL_LADEN:
            default:
                return I_MAX_A;
        }
    }

    void stromRegeln() {
        const float sollStromA = zielStromAmpere();
        const float diffA = sollStromA - stromA;

        // P-Regler mit Totzone, da hoeherer PWM-Wert den Strom erhoeht
        constexpr float TOTZONE_A = 0.02f;
        if (fabsf(diffA) <= TOTZONE_A) {
            return;
        }

        int schritt = 1;
        const float absDiff = fabsf(diffA);
        if (absDiff > 0.30f) {
            schritt = 6;
        } else if (absDiff > 0.10f) {
            schritt = 2;
        }

        if (diffA > 0.0f) {
            pwmDuty += schritt;
        } else {
            pwmDuty -= schritt;
        }

        if (pwmDuty < 0) {
            pwmDuty = 0;
        } else if (pwmDuty > PWM_MAX_DUTY) {
            pwmDuty = PWM_MAX_DUTY;
        }

        ledcWrite(PWM_CHANNEL, pwmDuty);
    }

    void updateLeds() const {
        digitalWrite(PIN_LED_ROT,   zustand == LadeZustand::VOLL_LADEN ? HIGH : LOW);
        digitalWrite(PIN_LED_GELB,  zustand == LadeZustand::REDUZIERT_LADEN ? HIGH : LOW);
        digitalWrite(PIN_LED_GRUEN, zustand == LadeZustand::AKKU_VOLL ? HIGH : LOW);
    }
};

#endif