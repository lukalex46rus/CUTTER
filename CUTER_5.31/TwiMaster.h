// TwiMaster.h //////////////////////////////////////////////////////////////////
//// Мастер TWI/I2C на аппаратуре ATmega328P. namespace twi. Без Wire. /////////
//// write / read / writeRead (repeated START), probe, recover.                //
////                                                                           //
//// Транзакция собрана из примитивов detail:: — публичные функции отличаются  //
//// только порядком вызова.                                                   //
////                                                                           //
//// КАЖДОЕ ожидание с таймаутом: оборванный шлейф не вешает программу.        //
//// stop() вызывается на любом пути, включая таймаут — шина не остаётся       //
//// захваченной. recover() расклинивает залипшую SDA девятью клоками.         //
////////////////////////////////////////////////////////////////////////////////
#pragma once
#include <Arduino.h>
#include <util/twi.h>

namespace twi {

enum class Err : uint8_t { Ok = 0, Timeout, NackAddr, NackData, Bus };

// Байт на 100 кГц = 90 мкс. Запас x30 покрывает растягивание клока слейвом.
constexpr uint16_t TIMEOUT_US = 3000;

inline void stop() noexcept {
    TWCR = _BV(TWINT) | _BV(TWSTO) | _BV(TWEN);
    const uint32_t t0 = micros();
    while (TWCR & _BV(TWSTO)) { if (micros() - t0 > TIMEOUT_US) break; }
}

// Слейв мог оборваться на середине байта и держать SDA низкой.
// 9 клоков SCL выталкивают его, затем ручной STOP (SDA low->high при SCL high).
inline void recover() noexcept {
    TWCR = 0;
    pinMode(SCL, OUTPUT);
    pinMode(SDA, INPUT_PULLUP);
    for (uint8_t i = 0; i < 9 && digitalRead(SDA) == LOW; ++i) {
        digitalWrite(SCL, LOW);  delayMicroseconds(5);
        digitalWrite(SCL, HIGH); delayMicroseconds(5);
    }
    pinMode(SDA, OUTPUT);
    digitalWrite(SDA, LOW);  delayMicroseconds(5);
    digitalWrite(SCL, HIGH); delayMicroseconds(5);
    digitalWrite(SDA, HIGH); delayMicroseconds(5);
}

inline void begin(uint32_t hz = 400000UL) noexcept {
    recover();
    pinMode(SDA, INPUT_PULLUP);                                            // страховка; рабочие — внешние 4.7к
    pinMode(SCL, INPUT_PULLUP);
    TWSR = 0;                                                              // предделитель 1
    uint32_t br = (F_CPU / hz - 16UL) / 2UL;
    if (br < 10)  br = 10;                                                 // выше 400 кГц не выходим
    if (br > 255) br = 255;
    TWBR = static_cast<uint8_t>(br);
    TWCR = _BV(TWEN);
}

inline void end() noexcept { TWCR = 0; }

namespace detail {

inline bool waitInt() noexcept {
    const uint32_t t0 = micros();
    while (!(TWCR & _BV(TWINT))) { if (micros() - t0 > TIMEOUT_US) return false; }
    return true;
}

// START или repeated START — аппаратура различает по состоянию шины
inline Err start() noexcept {
    TWCR = _BV(TWINT) | _BV(TWSTA) | _BV(TWEN);
    if (!waitInt()) return Err::Timeout;
    const uint8_t st = TW_STATUS;
    return (st == TW_START || st == TW_REP_START) ? Err::Ok : Err::Bus;
}

inline Err address(uint8_t addr, bool read) noexcept {
    TWDR = static_cast<uint8_t>((addr << 1) | (read ? 1U : 0U));
    TWCR = _BV(TWINT) | _BV(TWEN) | (read ? _BV(TWEA) : 0);
    if (!waitInt()) return Err::Timeout;
    const uint8_t st = TW_STATUS;
    return (st == (read ? TW_MR_SLA_ACK : TW_MT_SLA_ACK)) ? Err::Ok : Err::NackAddr;
}

inline Err send(const uint8_t* p, uint8_t n) noexcept {
    for (uint8_t i = 0; i < n; ++i) {
        TWDR = p[i];
        TWCR = _BV(TWINT) | _BV(TWEN);
        if (!waitInt()) return Err::Timeout;
        if (TW_STATUS != TW_MT_DATA_ACK) return Err::NackData;
    }
    return Err::Ok;
}

// ACK на все байты кроме последнего, на последний — NACK (иначе слейв
// продолжит держать шину и следующий START не пройдёт).
inline Err recv(uint8_t* p, uint8_t n) noexcept {
    for (uint8_t i = 0; i < n; ++i) {
        const bool last = (i == static_cast<uint8_t>(n - 1U));
        TWCR = _BV(TWINT) | _BV(TWEN) | (last ? 0 : _BV(TWEA));
        if (!waitInt()) return Err::Timeout;
        const uint8_t st = TW_STATUS;
        if (last ? (st != TW_MR_DATA_NACK) : (st != TW_MR_DATA_ACK)) return Err::Bus;
        p[i] = TWDR;
    }
    return Err::Ok;
}

} // namespace detail

inline Err write(uint8_t addr, const uint8_t* p, uint8_t n) noexcept {
    Err e = detail::start();
    if (e == Err::Ok) e = detail::address(addr, false);
    if (e == Err::Ok) e = detail::send(p, n);
    stop();
    return e;
}

inline Err read(uint8_t addr, uint8_t* p, uint8_t n) noexcept {
    Err e = detail::start();
    if (e == Err::Ok) e = detail::address(addr, true);
    if (e == Err::Ok) e = detail::recv(p, n);
    stop();
    return e;
}

// Команда + ответ без освобождения шины между фазами (регистры I2C-датчиков)
inline Err writeRead(uint8_t addr, const uint8_t* tx, uint8_t txLen,
                     uint8_t* rx, uint8_t rxLen) noexcept {
    Err e = detail::start();
    if (e == Err::Ok) e = detail::address(addr, false);
    if (e == Err::Ok) e = detail::send(tx, txLen);
    if (e == Err::Ok) e = detail::start();                                  // repeated START
    if (e == Err::Ok) e = detail::address(addr, true);
    if (e == Err::Ok) e = detail::recv(rx, rxLen);
    stop();
    return e;
}

// Проверка наличия устройства: ACK на адрес без данных
inline bool probe(uint8_t addr) noexcept { return write(addr, nullptr, 0) == Err::Ok; }

} // namespace twi //