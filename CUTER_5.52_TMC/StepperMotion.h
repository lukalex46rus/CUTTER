// StepperMotion.h //////////////////////////////////////////////////////////////
//// Трапецеидальный профиль разгона. Класс motion::Trapezoid. ////////////////
//// Последовательность интервалов между шагами, закон AVR446, только целые. ///
////                                                                           //
//// ЧИСТЫЙ АЛГОРИТМ: не знает про rpm, микрошаги, пины, чип и проект.         //
//// Единицы — шаги и микросекунды. Включает только <stdint.h>, собирается     //
//// на ПК для сверки последовательности с float-эталоном без стенда.          //
////                                                                           //
//// Законы: c0 задаётся снаружи; разгон c -= (2c+rest)/(4n+1);                //
////         торможение c -= (2c+rest)/(-4*remaining+1); крейсер c = cruiseUs. //
////                                                                           //
//// Шагов меньше разгон+торможение -> треугольный профиль, фазы делятся       //
//// пропорционально accelSteps/decelSteps. Пропорция из самих длин фаз.       //
////                                                                           //
//// share(): произведение r*part в 64 битах — при whole>65535 иначе           //
//// переполнение (micro=32/rpm=1000 даёт whole=355556).                       //
////                                                                           //
//// configure() и start() вызывать при остановленном движении.                //
////////////////////////////////////////////////////////////////////////////////
#pragma once
#include <stdint.h>

namespace motion {

class Trapezoid {
public:
    // cruiseUs   — интервал на полной скорости
    // firstUs    — первый интервал (c0)
    // accelSteps — шагов на разгон до полной скорости
    // decelSteps — шагов на торможение с полной скорости
    // minUs      — пол интервала (потолок частоты шагов)
    void configure(uint32_t cruiseUs, uint32_t firstUs,
                   uint32_t accelSteps, uint32_t decelSteps, uint32_t minUs) noexcept {
        cruiseUs_   = cruiseUs ? cruiseUs : 1;
        firstUs_    = firstUs ? firstUs : cruiseUs_;
        accelFull_  = accelSteps;
        decelFull_  = decelSteps;
        minUs_      = minUs ? minUs : 1;
        if (cruiseUs_ < minUs_) cruiseUs_ = minUs_;
        if (firstUs_  < minUs_) firstUs_  = minUs_;
        reset();
    }

    void start(uint32_t steps) noexcept {
        remaining_ = steps;
        done_      = 0;
        rest_      = 0;
        if (steps == 0) { accel_ = 0; decel_ = 0; interval_ = 0; return; }

        accel_ = accelFull_;
        decel_ = decelFull_;
        const uint32_t whole = accelFull_ + decelFull_;
        if (steps < whole) {                                               // треугольный профиль
            accel_ = share(steps, accelFull_, whole);
            decel_ = steps - accel_;
        }
        interval_ = firstUs_;
    }

    // Шаг выдан: учёт и пересчёт паузы до следующего
    void step() noexcept {
        if (remaining_ == 0) return;
        ++done_;
        --remaining_;
        if (remaining_ == 0) { interval_ = 0; return; }
        advance();
    }

    void reset() noexcept {
        remaining_ = 0; done_ = 0; rest_ = 0;
        accel_ = 0; decel_ = 0; interval_ = 0;
    }

    uint32_t interval()  const noexcept { return interval_; }
    uint32_t remaining() const noexcept { return remaining_; }
    uint32_t completed() const noexcept { return done_; }
    bool     done()      const noexcept { return remaining_ == 0; }
    uint32_t cruiseUs()  const noexcept { return cruiseUs_; }
    uint32_t firstUs()   const noexcept { return firstUs_; }

private:
    // total*part/whole без переполнения.
    // total = q*whole + r  =>  total*part/whole = q*part + r*part/whole
    // q*part < total всегда (part < whole). А r*part достигает whole², и при
    // whole > 65535 это выходит за uint32: micro=32/rpm=1000 даёт whole=355556,
    // whole²=1.26e11. Поэтому произведение в 64 битах. Вызов редкий (start
    // задания), ~400 Б flash на 64-битное деление против тихого переполнения.
    static uint32_t share(uint32_t total, uint32_t part, uint32_t whole) noexcept {
        if (whole == 0) return total / 2;
        if (part == 0) return 0;
        if (part >= whole) return total;
        const uint32_t q = total / whole;
        const uint32_t r = total % whole;
        return q * part + static_cast<uint32_t>((static_cast<uint64_t>(r) * part) / whole);
    }

    void advance() noexcept {
        if (remaining_ <= decel_) {
            if (done_ == accel_) rest_ = 0;                                // стык треугольного профиля
            const int32_t k   = -4 * static_cast<int32_t>(remaining_) + 1;  // <= -3, деления на 0 нет
            const int32_t num = 2 * static_cast<int32_t>(interval_) + rest_;
            interval_ = static_cast<uint32_t>(static_cast<int32_t>(interval_) - num / k);
            rest_ = num % k;
        } else if (done_ < accel_) {
            const int32_t k   = 4 * static_cast<int32_t>(done_) + 1;        // >= 5
            const int32_t num = 2 * static_cast<int32_t>(interval_) + rest_;
            interval_ = static_cast<uint32_t>(static_cast<int32_t>(interval_) - num / k);
            rest_ = num % k;
        } else {
            interval_ = cruiseUs_;
            rest_ = 0;
        }
        if (interval_ < cruiseUs_) interval_ = cruiseUs_;                   // быстрее крейсера нельзя
        if (interval_ < minUs_)    interval_ = minUs_;
    }

    uint32_t cruiseUs_   = 1000;
    uint32_t firstUs_    = 10000;
    uint32_t accelFull_  = 0;
    uint32_t decelFull_  = 0;
    uint32_t minUs_      = 20;
    uint32_t accel_      = 0;
    uint32_t decel_      = 0;
    uint32_t interval_   = 0;
    uint32_t remaining_  = 0;
    uint32_t done_       = 0;
    int32_t  rest_       = 0;
};

} // namespace motion //