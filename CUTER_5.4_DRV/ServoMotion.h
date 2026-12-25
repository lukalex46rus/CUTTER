// ServoMotion.h ////////////////////////////////////////////////////////////////
//// Механика и автомат привода. Класс servo::Mech, enum servo::Phase. /////////
//// Две позиции posA/posB, время хода, выдержка, цикл A->B->A.                 //
////                                                                           //
//// ПЕРЕНОСИМЫЙ: Config.h не включается, как и в ServoDriver.h. Обобщённый     //
//// автомат двух позиций — клапан, прижим, пробойник, нож. Направление и       //
//// смысл позиций задаёт проект: CUTER маппит posA = поднят, posB = опущен.    //
////                                                                           //
//// РАЗДЕЛЕНИЕ НАСТРОЕК ПО СМЫСЛУ:                                            //
////   setup()     — геометрия и время хода, меняется при каждой калибровке    //
////   setPolicy() — поведение (пол фазы, снимать ли PWM), задаётся один раз    //
//// Держать их в одном setup() из шести аргументов значило бы два uint16_t     //
//// подряд, которые легко перепутать местами без ошибки компиляции.            //
////                                                                           //
//// МИКРОСЕКУНД НЕ ЗНАЕТ — перевод в импульс делает ServoDriver.               //
//// Полный диапазон спрашивается у сервы (s.range()), своего нет.              //
////                                                                           //
//// КРИТИЧНО: время фазы только в uint32_t. На AVR uint16*uint16 = 16 бит:     //
//// 1850*48 = 88800 переполнялось в 23264, нож не дорезал.                      //
////                                                                           //
//// resync() пересчитывает активную фазу после смены геометрии: реальное       //
//// положение вала неизвестно (currentPos() — последняя КОМАНДА), поэтому      //
//// ждём время ПОЛНОГО хода — заведомо хватит из любой точки диапазона.        //
////////////////////////////////////////////////////////////////////////////////
#pragma once
#include <Arduino.h>
#include "ServoDriver.h"

namespace servo {

enum class Phase : uint8_t { Idle, Active, Return };

// Время фазы пропорционально пройденному углу, с полом minMs.
// Всё в uint32_t: произведение travelMs*span не должно упереться в 16 бит.
inline uint32_t spanMs(uint32_t travelMs, uint16_t from, uint16_t to,
                       uint16_t range, uint16_t minMs) noexcept {
    const uint32_t span = (from > to) ? (from - to) : (to - from);
    if (range == 0) return minMs;
    const uint32_t ms = (travelMs * span) / range;
    return ms < minMs ? minMs : ms;
}

class Mech {
public:
    // Геометрия и время хода.
    // КОНТРАКТ: вызывать ТОЛЬКО при phase_ == Idle ИЛИ непосредственно перед
    // resync(). Вызов при активной фазе без последующего resync() оставит
    // waitMs_ от старой геометрии — нож поедёт по неверному расписанию.
    // В CUTER applySettings() всегда вызывает setup() затем resync().
    void setup(uint16_t posA, uint16_t posB, uint16_t travelMs, uint16_t holdMs) noexcept {
        posA_ = posA; posB_ = posB;
        travelMs_ = travelMs; holdMs_ = holdMs;
    }

    // Поведение. Один раз при инициализации, до первого движения.
    //   minMs      — пол длительности фазы (серва не успевает за нулевым ходом)
    //   detachIdle — снимать PWM в покое. false = держать момент постоянно.
    void setPolicy(uint16_t minMs, bool detachIdle) noexcept {
        minMs_ = minMs ? minMs : 1;
        detachIdle_ = detachIdle;
    }

    // Полный цикл: вниз (Active), выдержка, вверх (Return), Idle.
    // false = автомат занят, цикл не запущен.
    template<uint8_t PIN, uint16_t PER>
    bool startCycle(Servo<PIN, PER>& s) noexcept {
        if (phase_ != Phase::Idle) return false;
        if (!s.isAttached()) s.attach();
        s.writePos(posB_);
        waitMs_ = spanMs(travelMs_, posA_, posB_, s.range(), minMs_) + holdMs_;
        t0_ = millis();
        phase_ = Phase::Active;
        return true;
    }

    // Продвижение автомата. true = ещё занят. Ничего не ждёт.
    template<uint8_t PIN, uint16_t PER>
    bool poll(Servo<PIN, PER>& s) noexcept {
        if (phase_ == Phase::Idle) return false;
        if (millis() - t0_ < waitMs_) return true;
        if (phase_ == Phase::Active) {
            s.writePos(posA_);
            waitMs_ = spanMs(travelMs_, posB_, posA_, s.range(), minMs_);
            t0_ = millis();
            phase_ = Phase::Return;
            return true;
        }
        phase_ = Phase::Idle;
        if (detachIdle_) s.detach();
        return false;
    }

    // Прервать: ехать в безопасную posA, фазу Return отсчитать заново.
    template<uint8_t PIN, uint16_t PER>
    void abort(Servo<PIN, PER>& s) noexcept {
        if (!s.isAttached()) s.attach();
        s.writePos(posA_);
        waitMs_ = spanMs(travelMs_, posB_, posA_, s.range(), minMs_);
        t0_ = millis();
        phase_ = Phase::Return;
    }

    // Встать в posA без цикла, автомат в Idle.
    template<uint8_t PIN, uint16_t PER>
    void park(Servo<PIN, PER>& s) noexcept {
        if (!s.isAttached()) s.attach();
        s.writePos(posA_);
        phase_ = Phase::Idle;
    }

    // Пересчёт активной фазы после смены геометрии.
    // Реальное положение вала неизвестно: currentPos() — последняя КОМАНДА,
    // не факт. Считать от него нельзя — во время хода он уже равен цели.
    // Поэтому ждём время ПОЛНОГО хода: хватит из любой точки диапазона.
    // Из Active тоже уходим в Return: прервать рез безопаснее, чем продолжить
    // его по геометрии, которой больше нет.
    template<uint8_t PIN, uint16_t PER>
    void resync(Servo<PIN, PER>& s) noexcept {
        if (phase_ == Phase::Idle) return;
        s.writePos(posA_);
        waitMs_ = travelMs_ < minMs_ ? minMs_ : travelMs_;
        t0_ = millis();
        phase_ = Phase::Return;
    }

    bool busy() const noexcept { return phase_ != Phase::Idle; }
    Phase phase() const noexcept { return phase_; }

private:
    uint16_t posA_     = 0;
    uint16_t posB_     = 0;
    uint16_t travelMs_ = 500;
    uint16_t holdMs_   = 0;
    uint16_t minMs_    = 5;
    bool     detachIdle_ = false;
    Phase    phase_    = Phase::Idle;
    uint32_t waitMs_   = 0;
    uint32_t t0_       = 0;
};

} // namespace servo //