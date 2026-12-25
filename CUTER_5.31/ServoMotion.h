// ServoMotion.h ////////////////////////////////////////////////////////////////
//// Механика и автомат привода. Класс servo::Mech, enum servo::Phase. /////////
//// Две позиции posA/posB, время хода, выдержка, цикл A->B->A.                //
////                                                                           //
//// Обобщённый: направление и смысл позиций задаёт проект. CUTER маппит       //
//// posA = нож поднят (безопасно), posB = нож опущен (рез).                    //
////                                                                           //
//// МИКРОСЕКУНД НЕ ЗНАЕТ — перевод в импульс делает ServoDriver.              //
//// Полный диапазон спрашивается у сервы (s.range()), своего нет.             //
////                                                                           //
//// КРИТИЧНО: время фазы только в uint32_t. На AVR uint16*uint16 = 16 бит:    //
//// 1850*48 = 88800 переполнялось в 23264, нож не дорезал.                     //
////                                                                           //
//// resync() пересчитывает активную фазу после смены геометрии: реальное      //
//// положение вала неизвестно, поэтому ждём время ПОЛНОГО хода.               //
////////////////////////////////////////////////////////////////////////////////
#pragma once
#include <Arduino.h>
#include "Config.h"
#include "ServoDriver.h"

namespace servo {

enum class Phase : uint8_t { Idle, Active, Return };

class Mech {
public:
    void setup(uint16_t posA, uint16_t posB, uint16_t travelMs, uint16_t holdMs) noexcept {
        posA_ = posA; posB_ = posB;
        travelMs_ = travelMs; holdMs_ = holdMs;
    }

    uint16_t posA() const noexcept { return posA_; }
    uint16_t posB() const noexcept { return posB_; }
    bool     busy() const noexcept { return phase_ != Phase::Idle; }

    template<uint8_t PIN, uint16_t PER>
    bool startCycle(Servo<PIN, PER>& s) noexcept {
        if (phase_ != Phase::Idle) return false;                           // защита от двойного старта
        if (!s.isAttached()) s.attach();
        s.writePos(posB_);
        waitMs_ = spanMs(travelMs_, posA_, posB_, s.range()) + holdMs_;
        t0_     = millis();
        phase_  = Phase::Active;
        return true;
    }

    // Аварийный возврат в posA с той же выдержкой, что и обычный возврат
    template<uint8_t PIN, uint16_t PER>
    void abort(Servo<PIN, PER>& s) noexcept {
        if (phase_ == Phase::Idle) return;
        s.writePos(posA_);
        waitMs_ = spanMs(travelMs_, posB_, posA_, s.range());
        t0_     = millis();
        phase_  = Phase::Return;
    }

    template<uint8_t PIN, uint16_t PER>
    bool poll(Servo<PIN, PER>& s) noexcept {
        if (phase_ == Phase::Idle) return false;
        if (millis() - t0_ < waitMs_) return true;
        if (phase_ == Phase::Active) {
            s.writePos(posA_);
            waitMs_ = spanMs(travelMs_, posB_, posA_, s.range());
            t0_     = millis();
            phase_  = Phase::Return;
            return true;
        }
        phase_ = Phase::Idle;
        if (cfg::SERVO_DETACH_IDLE) s.detach();
        return false;
    }

    // Парковка в безопасное положение без запуска цикла
    template<uint8_t PIN, uint16_t PER>
    void park(Servo<PIN, PER>& s) noexcept {
        if (!s.isAttached()) s.attach();
        s.writePos(posA_);
        phase_ = Phase::Idle;
    }
		
    // Пересчёт активной фазы после смены геометрии (setup() меняет только данные).
    //
    // Реальное положение вала неизвестно: Servo::currentPos() — последняя
    // КОМАНДА, а не факт, обратной связи нет. Считать от него нельзя — во время
    // хода он уже равен цели, span выйдет нулевым.
    //
    // Поэтому едем в posA и ждём время ПОЛНОГО хода: хватит из любой точки
    // диапазона. Перестраховка до travelMs вместо обычных десятков мс, но
    // случай редкий (правка настроек посреди движения ножа).
    //
    // Из Active тоже уходим в Return: прервать рез безопаснее, чем продолжить
    // его по геометрии, которой больше нет.
    template<uint8_t PIN, uint16_t PER>
    void resync(Servo<PIN, PER>& s) noexcept {
        if (phase_ == Phase::Idle) return;
        s.writePos(posA_);
        waitMs_ = (travelMs_ < cfg::SERVO_MIN_MS) ? cfg::SERVO_MIN_MS : travelMs_;
        t0_     = millis();
        phase_  = Phase::Return;
    }	

private:
    static uint16_t spanMs(uint16_t travelMs, uint16_t from, uint16_t to, uint16_t range) noexcept {
        if (range == 0) return cfg::SERVO_MIN_MS;
        const uint32_t span = (from > to) ? (from - to) : (to - from);
        uint32_t ms = (static_cast<uint32_t>(travelMs) * span) / range;
        if (ms < cfg::SERVO_MIN_MS) ms = cfg::SERVO_MIN_MS;
        return static_cast<uint16_t>(ms);
    }

    uint16_t posA_     = 0;
    uint16_t posB_     = 0;
    uint16_t travelMs_ = 0;
    uint16_t holdMs_   = 0;
    Phase    phase_    = Phase::Idle;
    uint16_t waitMs_   = 0;
    uint32_t t0_       = 0;
};

} // namespace servo //