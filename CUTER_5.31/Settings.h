// Settings.h ///////////////////////////////////////////////////////////////////
//// Настройки в EEPROM: сигнатура раскладки + CRC8 + санитизация диапазонов.//
////                                                                           //
//// ПОЧЕМУ ОДНА СТРУКТУРА: разрозненные EEPROM.get по адресам давали          //
//// рассинхрон типов (микрошаг писался как uint16, читался как uint8).        //
//// Здесь один блок, один CRC, одна точка валидации.                          //
////                                                                           //
//// ПРОИЗВОДНЫЕ НЕ ХРАНЯТСЯ. stepsPerMm() считается на месте вызова —         //
//// конструктивно убирает класс ошибок «пересчитал до присвоения».            //
////                                                                           //
//// CRC вынесен в Crc8.h: нужен и здесь, и в будущих пакетных обменах.        //
//// Обобщённую обёртку EEPROM не выделяли: генерика тут ~10 строк,            //
//// остальное проектное. Вернёмся, когда появится второй хранимый блок.       //
////                                                                           //
//// eeprom_update_block пишет только изменённые байты — износ минимален.      //
////////////////////////////////////////////////////////////////////////////////
#pragma once
#include <Arduino.h>
#include <avr/eeprom.h>
#include <math.h>
#include "Config.h"
#include "Numeric.h"
#include "Crc8.h"

namespace settings {

// Порядок полей менять нельзя без подъёма cfg::EE_KEY.
// На AVR выравнивание 1 байт, padding отсутствует: sizeof = 15.
struct Data {
    uint8_t  key;                                                          // сигнатура раскладки
    float    pulley;                                                       // эффективный диаметр валов, мм
    uint8_t  angleUp;                                                      // нож поднят
    uint8_t  angleDown;                                                    // нож опущен
    uint16_t travelMs;                                                     // мс на полный ход сервы
    uint8_t  microsteps;
    uint16_t servoUsMin;                                                   // импульс в позиции 0, мкс
    uint16_t servoUsMax;                                                   // импульс в полном ходу, мкс
    uint8_t  crc;                                                          // всегда последний
};

class Store {
public:
    Data d{};
    bool restored = false;                                                 // EEPROM был сброшен к дефолтам

    void begin() noexcept {
        eeprom_read_block(&d, reinterpret_cast<const void*>(cfg::EE_ADDR), sizeof(Data));
        if (d.key != cfg::EE_KEY || d.crc != crc::crc8(bytes(), sizeof(Data) - 1)) {
            reset();
            save();
            restored = true;
            return;
        }
        if (sanitize()) save();
    }

    void reset() noexcept {
        d.key         = cfg::EE_KEY;
        d.pulley      = cfg::PULLEY_DEF;
        d.angleUp     = cfg::ANGLE_UP_DEF;
        d.angleDown   = cfg::ANGLE_DOWN_DEF;
        d.travelMs    = cfg::SERVO_TIME_DEF;
        d.microsteps  = cfg::MICROSTEP_DEF;
        d.servoUsMin  = cfg::SERVO_US_DEF_MIN;
        d.servoUsMax  = cfg::SERVO_US_DEF_MAX;
        d.crc         = 0;
    }

    void save() noexcept {
        sanitize();
        d.crc = crc::crc8(bytes(), sizeof(Data) - 1);
        eeprom_update_block(&d, reinterpret_cast<void*>(cfg::EE_ADDR), sizeof(Data));
    }

    // Шагов на мм по актуальным настройкам. Устареть не может по построению.
    float stepsPerMm() const noexcept {
        return (static_cast<float>(cfg::MOTOR_STEPS) * d.microsteps) /
               (3.14159265f * d.pulley);
    }

    // Мусор в EEPROM не должен уводить мотор в бесконечный прогон:
    // нулевой диаметр давал stepPerMM = inf -> static_cast<int32_t> = UB.
    bool sanitize() noexcept {
        bool ch = false;

        if (isnan(d.pulley) || d.pulley < cfg::PULLEY_MIN || d.pulley > cfg::PULLEY_MAX) {
            d.pulley = cfg::PULLEY_DEF; ch = true;
        }
        if (d.angleUp   > cfg::ANGLE_MAX) { d.angleUp   = cfg::ANGLE_UP_DEF;   ch = true; }
        if (d.angleDown > cfg::ANGLE_MAX) { d.angleDown = cfg::ANGLE_DOWN_DEF; ch = true; }
        if (d.angleUp >= d.angleDown) {                                    // нож обязан ходить вниз
            d.angleUp = cfg::ANGLE_UP_DEF; d.angleDown = cfg::ANGLE_DOWN_DEF; ch = true;
        }
        if (d.travelMs < cfg::SERVO_TIME_MIN || d.travelMs > cfg::SERVO_TIME_MAX) {
            d.travelMs = cfg::SERVO_TIME_DEF; ch = true;
        }
        const uint8_t ms = num::pow2Floor(d.microsteps, cfg::MICROSTEP_MAX);
        if (ms != d.microsteps) { d.microsteps = ms; ch = true; }

        // Границы импульса: за пределами 400..2600 серва упирается механически
        if (d.servoUsMin < cfg::SERVO_US_LIMIT_MIN || d.servoUsMin > cfg::SERVO_US_LIMIT_MAX) {
            d.servoUsMin = cfg::SERVO_US_DEF_MIN; ch = true;
        }
        if (d.servoUsMax < cfg::SERVO_US_LIMIT_MIN || d.servoUsMax > cfg::SERVO_US_LIMIT_MAX) {
            d.servoUsMax = cfg::SERVO_US_DEF_MAX; ch = true;
        }
        if (d.servoUsMax < static_cast<uint16_t>(d.servoUsMin + cfg::SERVO_US_SPAN_MIN)) {
            d.servoUsMin = cfg::SERVO_US_DEF_MIN;
            d.servoUsMax = cfg::SERVO_US_DEF_MAX; ch = true;
        }

        if (d.key != cfg::EE_KEY) { d.key = cfg::EE_KEY; ch = true; }
        return ch;
    }

private:
    const uint8_t* bytes() const noexcept { return reinterpret_cast<const uint8_t*>(&d); }
};

} // namespace settings //