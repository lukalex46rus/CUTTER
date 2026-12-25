// ServoDriver.h ////////////////////////////////////////////////////////////////
//// Драйвер сервопривода. Класс servo::Servo<PIN,PERIOD_US>. //////////////////
//// Позиция <-> длительность импульса, границы, мягкие лимиты.                //
////                                                                           //
//// НЕ знает про механику: сколько позиций, куда едет, сколько ждать.         //
//// Config.h не включается — переносится в любой проект с сервой.             //
////                                                                           //
//// ЛИМИТЫ В РАНТАЙМЕ: у MG996R разброс 540/2400 от экземпляра к экземпляру,  //
//// ищется замером. Задаются в begin()/setLimits(), правятся из меню и        //
//// кладутся в EEPROM без перепрошивки. Цена — 6 Б RAM.                       //
////                                                                           //
//// Инвариант: currentPos() = последняя КОМАНДА, не фактическое положение.    //
//// Обратной связи нет; прямого writeUs() наружу нет намеренно — он бы        //
//// этот инвариант сломал.                                                    //
////////////////////////////////////////////////////////////////////////////////
#pragma once
#include <Arduino.h>
#include "PwmTimer1.h"

namespace servo {

template<uint8_t PIN, uint16_t PERIOD_US = 20000>                          // 50 Гц — стандарт аналоговой сервы
class Servo {
public:
    gpio::Err begin(uint16_t usMin, uint16_t usMax, uint16_t range) noexcept {
        const gpio::Err e = ch_.begin();
        if (e != gpio::Err::Ok) return e;
        if (!setLimits(usMin, usMax, range)) return gpio::Err::BadMode;
        pos_ = 0;
        ch_.writeUs(posToUs(0));
        ch_.attach();
        return gpio::Err::Ok;
    }

    // Установить границы импульса и диапазон углов.
    // Валидация аппаратных границ (SERVO_US_LIMIT_MIN/MAX) — ответственность
    // вызывающего кода (Settings::sanitize). Этот метод проверяет только
    // внутреннюю согласованность: range > 0, usMin < usMax, usMax <= PERIOD.
    bool setLimits(uint16_t usMin, uint16_t usMax, uint16_t range) noexcept {
        if (range == 0 || usMin >= usMax || usMax > PERIOD_US) return false;
        usMin_ = usMin; usMax_ = usMax; range_ = range;
        return true;
    }

    // Позиция -> мкс. Только 32 бита: uint16*uint16 на AVR даёт 16 бит.
    uint16_t posToUs(uint16_t pos) const noexcept {
        if (pos > range_) pos = range_;
        return static_cast<uint16_t>(usMin_ +
            (static_cast<uint32_t>(pos) * (usMax_ - usMin_)) / range_);
    }

    void writePos(uint16_t pos) noexcept {
        if (pos > range_) pos = range_;                                    // мягкий лимит, в упор не гоним
        pos_ = pos;
        ch_.writeUs(posToUs(pos_));
    }

    void attach() noexcept { ch_.attach(); }
    void detach() noexcept { ch_.detach(); }
    bool isAttached() const noexcept { return ch_.isAttached(); }

    uint16_t range()      const noexcept { return range_; }
    uint16_t usMin()      const noexcept { return usMin_; }
    uint16_t usMax()      const noexcept { return usMax_; }
    uint16_t currentPos() const noexcept { return pos_; }
    uint16_t currentUs()  const noexcept { return ch_.currentUs(); }

private:
    pwm::Channel<PIN, PERIOD_US> ch_;
    uint16_t usMin_ = 1000;
    uint16_t usMax_ = 2000;
    uint16_t range_ = 180;
    uint16_t pos_   = 0;
};

} // namespace servo //