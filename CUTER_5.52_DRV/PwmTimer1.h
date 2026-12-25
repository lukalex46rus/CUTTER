// PwmTimer1.h //////////////////////////////////////////////////////////////////
//// Аппаратный PWM на Timer1 (ATmega328P). Класс pwm::Channel<PIN,PERIOD>.    //
//// Канал OC1A=D9 или OC1B=D10 — другие пины невозможны, отсюда имя файла.    //
////                                                                           //
//// ЧИСТОЕ ЖЕЛЕЗО: не знает про серву, углы и проект. Config.h не включается. //
////                                                                           //
//// Fast PWM mode 14, TOP=ICR1, предделитель 8. Тик 0.5 мкс -> OCR = мкс*2.   //
//// Период 20000 мкс -> ICR1=39999 -> 50 Гц. Ноль прерываний, ноль CPU.       //
//// Timer0 (micros/millis) не тронут, джиттера шаговику нет.                   //
////                                                                           //
//// ДВА канала делят таймер, период ОБЩИЙ. begin() настраивает Timer1 один     //
//// раз; второй канал с другим периодом отклоняется (BadMode).                 //
////                                                                           //
//// ВЛАДЕНИЕ ТАЙМЕРОМ: Timer1 может быть либо в режиме PWM (этот файл), либо   //
//// отдан шаговику (StepTimer1.h). Передача — только через releaseTimer()     //
//// (гасит таймер и обнуляет timerPeriod()), возврат — через begin().          //
//// Явный owner-счётчик не нужен: timerPeriod()==0 и есть признак «свободен». //
////                                                                           //
//// CUTER: нож на D10. D9 занят PDN_UART (TMC), второй канал недоступен.      //
////////////////////////////////////////////////////////////////////////////////
#pragma once
#include <Arduino.h>
#include "GPIO.h"

namespace pwm {
namespace detail {

// Период настроенного Timer1. 0 = таймер ещё не поднят / отдан шаговику.
// inline-функция с local static -> одна копия на всю программу (C++11).
inline uint16_t& timerPeriod() noexcept { static uint16_t p = 0; return p; }

// Полный сброс Timer1 в состояние «выключен». Вызывать перед передачей
// таймера шаговику или перед сменой режима PWM. После этого
// timerPeriod() == 0, оба канала OC1A/OC1B отключены от выводов,
// все прерывания сняты.
inline void timerRelease() noexcept {
    TCCR1A = 0;
    TCCR1B = 0;
    TIMSK1 = 0;                                                            // снять OCIE1A/OCIE1B/TOIE1
    TCNT1  = 0;
    ICR1   = 0;
    OCR1A  = 0;
    OCR1B  = 0;
    TIFR1  = _BV(ICF1) | _BV(OCF1A) | _BV(OCF1B) | _BV(TOV1);             // запись 1 гасит флаг
    timerPeriod() = 0;
}

} // namespace detail

template<uint8_t PIN, uint16_t PERIOD_US>
class Channel {
    static_assert(PIN == 9 || PIN == 10,
                  "pwm::Channel: Timer1 — только D9 (OC1A) или D10 (OC1B)");
    static_assert(PERIOD_US >= 100 && PERIOD_US <= 32000,
                  "pwm::Channel: период 100..32000 мкс (тик 0.5 мкс, TOP в uint16)");

    using Out = gpio::Static<PIN>;
    static constexpr bool useB() noexcept { return PIN == 10; }

    static void writeReg(uint16_t us) noexcept {
        const uint16_t ticks = static_cast<uint16_t>(us * 2UL);
        if (useB()) OCR1B = ticks; else OCR1A = ticks;
    }

    // COM-бит канала: убирает дублирование в attach/detach/releaseTimer.
    static uint8_t comBit() noexcept { return useB() ? _BV(COM1B1) : _BV(COM1A1); }

public:
    static constexpr uint16_t periodUs() noexcept { return PERIOD_US; }

    // Поднять Timer1 в режиме Fast PWM (mode 14) с периодом PERIOD_US.
    // Если таймер уже поднят этим же периодом — no-op (Ok).
    // Если таймер занят другим периодом — BadMode.
    // Если таймер был отдан шаговику — сначала вызвать releaseTimer(),
    // иначе timerPeriod() != 0 и begin() вернёт BadMode.
    static gpio::Err begin() noexcept {
        const gpio::Err e = Out::begin(gpio::Mode::Output);
        if (e != gpio::Err::Ok) return e;

        const uint16_t cur = detail::timerPeriod();
        if (cur == 0) {
            TCCR1A = _BV(WGM11);                                           // mode 14, каналы пока отключены
            TCCR1B = _BV(WGM13) | _BV(WGM12) | _BV(CS11);                  // TOP=ICR1, /8
            TCNT1  = 0;
            ICR1   = static_cast<uint16_t>(PERIOD_US * 2UL - 1UL);
            detail::timerPeriod() = PERIOD_US;
        } else if (cur != PERIOD_US) {
            return gpio::Err::BadMode;                                     // конфликт периодов между каналами
        }
        return gpio::Err::Ok;
    }

    // Привязать канал к выводу: выставить уровень ДО включения COM,
    // затем включить аппаратный PWM на этом пине.
    void attach() noexcept {
        Out::begin(gpio::Mode::Output);
        writeReg(us_);                                                     // уровень ДО включения PWM
        TCCR1A |= comBit();
        attached_ = true;
    }

    // Пин не оставляем висеть: держим LOW как обычный GPIO.
    // Таймер НЕ гасим: другой канал может остаться привязанным.
    void detach() noexcept {
        TCCR1A &= static_cast<uint8_t>(~comBit());
        Out::write(false);
        attached_ = false;
    }

    // Записать ширину импульса. Предполагает привязанный канал (attach).
    // Без attach значение попадёт в OCR, но COM-бит выключен — импульсов нет.
    void writeUs(uint16_t us) noexcept {
        if (us > PERIOD_US) us = PERIOD_US;                                // OCR выше TOP дал бы 100% заполнения
        us_ = us;
        writeReg(us_);
    }

    bool     isAttached() const noexcept { return attached_; }
    uint16_t currentUs()  const noexcept { return us_; }

    // Явно вернуть таймер в свободное состояние (для передачи шаговику).
    // Снимает оба канала (A и B) и гасит таймер целиком.
    //
    // ВАЖНО: экземпляры Channel НЕ сбрасываются. После releaseTimer() все
    // они становятся невалидными. Перед повторным attach() обязательно
    // вызвать writeUs() для установки актуальной ширины импульса.
    // Старое us_ НЕ сбрасывается автоматически.
    static void releaseTimer() noexcept {
        TCCR1A &= static_cast<uint8_t>(~(_BV(COM1A1) | _BV(COM1B1)));
        detail::timerRelease();
    }

private:
    uint16_t us_       = 0;
    bool     attached_ = false;
};

} // namespace pwm //