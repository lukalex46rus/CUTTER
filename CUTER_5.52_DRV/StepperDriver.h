// StepperDriver.h //////////////////////////////////////////////////////////////
//// Драйвер шаговой оси. Класс step::Core, struct step::ChipInfo. /////////////
//// Пины STEP/DIR/EN/MS, задание move/jog, пауза, включение драйвера.          //
////                                                                           //
//// РАЗРЕЗ: Core знает мотор и чип (rpm/микрошаги -> интервалы и длины фаз),  //
//// StepperMotion — чистая математика профиля.                                //
////                                                                           //
//// ВИРТУАЛЬНОСТЬ: горячий путь (poll/pulse) НЕвиртуальный. Виртуальные       //
//// только холодные крючки (msBegin/applyMicrostep/chipBegin/setCurrent).     //
//// Плата за расширяемость: 2 Б vptr + ~10 Б vtable.                          //
////                                                                           //
//// poll() НИЧЕГО НЕ ЖДЁТ: сравнивает micros() и сразу выходит. Оригинал      //
//// BasicStepperDriver крутил busy-wait и вешал цикл на период шага.          //
////                                                                           //
//// Пауза = заморозка (один bool), состояние профиля не копируется.           //
////////////////////////////////////////////////////////////////////////////////
#pragma once
#include <Arduino.h>
#include "Config.h"
#include "Numeric.h"
#include "StepperMotion.h"
#include "GPIO.h"

namespace step {

enum class Run : uint8_t { Idle, Move, Jog };
constexpr uint8_t kFloorUs = 20;                                           // потолок 50 кГц

// Описание чипа. Значения рабочие, с запасом относительно datasheet.
struct ChipInfo {
    uint8_t  maxUstep;                                                     // 16 / 32 / 256
    uint8_t  msPins;                                                       // 3 = A4988/DRV8825, 2 = TMC
    uint8_t  msLen;                                                        // записей в msTable
    uint8_t  enActiveLow;                                                  // 1 = ENABLE активен низким
    uint8_t  stepHighUs;                                                   // минимум высокого уровня STEP
    uint8_t  stepLowUs;                                                    // минимум низкого уровня STEP
    uint8_t  dirSetupUs;                                                   // DIR -> фронт STEP
    uint16_t wakeUs;                                                       // ENABLE -> первый STEP
    const uint8_t* msTable;                                                // бит0=MS1, бит1=MS2, бит2=MS3
};

class Core {
    using Step = gpio::Static<cfg::PIN_STEP>;
    using Dir  = gpio::Static<cfg::PIN_DIR>;
    using En   = gpio::Static<cfg::PIN_EN>;

public:
    // Виртуальные крючки вызываются ОТСЮДА, а не из конструктора: объект к
    // этому моменту построен полностью, диспетчеризация корректна.
    // Виртуальный деструктор не нужен: объекты статические, удаления через базу нет.
    gpio::Err begin(const ChipInfo& info, uint16_t rpm, uint8_t ustep) noexcept {
        chip_ = info;
        minInterval_ = chip_.stepLowUs > kFloorUs ? chip_.stepLowUs : kFloorUs;
        if (minInterval_ < chip_.dirSetupUs) minInterval_ = chip_.dirSetupUs;

        gpio::Err e;
        e = Step::begin(gpio::Mode::Output); if (e != gpio::Err::Ok) return e;
        e = Dir::begin(gpio::Mode::Output);  if (e != gpio::Err::Ok) return e;
        e = En::begin(gpio::Mode::Output);   if (e != gpio::Err::Ok) return e;
        Step::clear();
        Dir::set();
        disable();                                                         // до первого задания не греем
        rpm_ = rpm ? rpm : 1;

        e = msBegin();   if (e != gpio::Err::Ok) return e;
        e = chipBegin(); if (e != gpio::Err::Ok) return e;
        return setMicrostep(ustep) ? gpio::Err::Ok : gpio::Err::BadMode;
    }

    // Возврат применённого микрошага (0 = ошибка). Округление вниз до степени 2.
    // Смена параметров профиля посреди движения запрещена — гасим задание.
    uint8_t setMicrostep(uint8_t ms) noexcept {
        if (run_ != Run::Idle) stop();
        const uint8_t v = num::pow2Floor(ms, chip_.maxUstep);
        if (v == 0 || !applyMicrostep(v)) return 0;
        micro_ = v;
        recalc();
        return micro_;
    }

    void setRpm(uint16_t rpm) noexcept {
        if (run_ != Run::Idle) stop();
        rpm_ = rpm ? rpm : 1;
        recalc();
    }
    uint8_t microstep() const noexcept { return micro_; }
    uint8_t maxUstep()  const noexcept { return chip_.maxUstep; }

    // delayMicroseconds точен до 16383 мкс. delay(wakeUs/1000) терял дробную
    // часть: у DRV8825 1700 мкс превращались в 1 мс вместо 1.7 мс.
    void enable() noexcept {
        En::write(!chip_.enActiveLow);
        on_ = true;
        if (chip_.wakeUs <= 16000U) delayMicroseconds(chip_.wakeUs);
        else delay(chip_.wakeUs / 1000U);
    }
    void disable() noexcept { En::write(chip_.enActiveLow != 0); on_ = false; }
    bool enabled() const noexcept { return on_; }

    void startMove(int32_t steps) noexcept {
        if (steps == 0) { stop(); return; }                                // защита от пустого задания
        forward_ = steps > 0;
        Dir::write(forward_);                                              // DIR задолго до первого STEP
        // -(steps+1)+1 безопасно для INT32_MIN, в отличие от -steps
        const uint32_t n = forward_ ? static_cast<uint32_t>(steps)
                                    : static_cast<uint32_t>(-(steps + 1)) + 1UL;
        prof_.start(n);
        run_    = Run::Move;
        paused_ = false;
        ensureOn();                                                        // до замера last_: wake не съест интервал
        last_ = micros();
    }

    // Непрерывный протяг постоянной скоростью, до stop(). Профиль не участвует.
    void startJog(int8_t dir) noexcept {
        if (dir == 0) { stop(); return; }
        const bool fwd = dir > 0;
        if (run_ == Run::Jog && forward_ == fwd && !paused_) return;        // уже идём туда же
        forward_ = fwd;
        Dir::write(forward_);
        run_    = Run::Jog;
        paused_ = false;
        ensureOn();
        last_ = micros();
    }

    void pause()  noexcept { if (run_ != Run::Idle && !paused_) { paused_ = true; Step::clear(); } }
    void resume() noexcept { if (paused_) { paused_ = false; last_ = micros(); } }
    void stop()   noexcept {
        if (run_ == Run::Idle && !paused_) return;
        run_ = Run::Idle;
        paused_ = false;
        prof_.reset();
        Step::clear();
    }

    // true = задание ещё активно (включая паузу). Ничего не ждёт.
    bool poll() noexcept {
        if (run_ == Run::Idle) return false;
        if (paused_) return true;
        const uint32_t iv  = (run_ == Run::Jog) ? jogUs_ : prof_.interval();
        const uint32_t now = micros();
        if (now - last_ < iv) return true;
        last_ = now;                                                       // без догона: при задержке не сыпем пачку шагов
        pulse();
        return run_ != Run::Idle;
    }

    bool    active()    const noexcept { return run_ != Run::Idle; }
    bool    paused()    const noexcept { return paused_; }
    int32_t remaining() const noexcept {
        return run_ == Run::Move ? static_cast<int32_t>(prof_.remaining()) : 0;
    }
    int32_t completed() const noexcept {
        return run_ == Run::Move ? static_cast<int32_t>(prof_.completed()) : 0;
    }

protected:
    // ---- холодные крючки: всё, чем чипы отличаются друг от друга --------------
    virtual gpio::Err msBegin() noexcept = 0;
    virtual bool      applyMicrostep(uint8_t ms) noexcept = 0;
    virtual gpio::Err chipBegin() noexcept { return gpio::Err::Ok; }        // TMC: UART-инициализация
    virtual void      setCurrent(uint8_t percent) noexcept { (void)percent; }
    ChipInfo chip_{};

private:
    void ensureOn() noexcept { if (!on_) enable(); }

    // Физика мотора -> числа для профиля. Вызывается редко (смена настроек),
    // поэтому float здесь допустим. Корень целочисленный, libm не нужен.
    void recalc() noexcept {
        uint32_t a = static_cast<uint32_t>(cfg::MOTOR_ACCEL) * micro_;      // микрошаг/с²
        if (a == 0) a = 1;
        const float vWant = (static_cast<float>(cfg::MOTOR_STEPS) * micro_ * rpm_) / 60.0f;

        uint32_t cruiseUs = static_cast<uint32_t>(1000000.0f / vWant);
        if (cruiseUs < minInterval_) cruiseUs = minInterval_;
        // Длины фаз считаем от ДОСТИЖИМОЙ скорости, а не от запрошенной.
        // Иначе при упоре в пол интервала (micro=32, rpm>469) профиль разгоняется
        // до скорости, которой никогда достигнет: торможение стартует не там.
        const float v = 1000000.0f / static_cast<float>(cruiseUs);

        // 676000*sqrt(2/a) == 21.3772*isqrt(2e9/a). Погрешность <=0.2% во всём
        // рабочем диапазоне — на порядок меньше самой аппроксимации 0.676.
        const uint32_t firstUs = (21377UL * num::isqrt32(2000000000UL / a)) / 1000UL;
        const uint32_t accelSteps = static_cast<uint32_t>(v * v / (2.0f * static_cast<float>(a)));
        const uint32_t decelSteps = static_cast<uint32_t>(static_cast<float>(accelSteps) *
                                                         cfg::MOTOR_ACCEL / cfg::MOTOR_DECEL);
        prof_.configure(cruiseUs, firstUs, accelSteps, decelSteps, minInterval_);

        jogUs_ = 60000000UL /
            (static_cast<uint32_t>(cfg::MOTOR_STEPS) * micro_ * cfg::JOG_RPM);
        if (jogUs_ < minInterval_) jogUs_ = minInterval_;
    }

    void pulse() noexcept {
        Step::set();
        delayMicroseconds(chip_.stepHighUs);
        Step::clear();
        if (run_ == Run::Jog) return;                                      // протяг без счёта шагов
        prof_.step();
        if (prof_.done()) run_ = Run::Idle;
    }

    motion::Trapezoid prof_;
    Run      run_         = Run::Idle;
    bool     paused_      = false;
    bool     on_          = false;
    bool     forward_     = true;
    uint8_t  micro_       = 1;
    uint8_t  minInterval_ = kFloorUs;
    uint16_t rpm_         = 60;
    uint32_t jogUs_       = 2500;
    uint32_t last_        = 0;
};

} // namespace step //