// TwiMaster.h //////////////////////////////////////////////////////////////////
//// Мастер TWI/I2C на аппаратуре ATmega328P. namespace twi. Без Wire. /////////
//// write / read / writeRead (repeated START), probe, recover.                 //
////                                                                           //
//// ЧАСТОТА — ОБЩИЙ РЕСУРС ШИНЫ, а не свойство устройства. Первый begin()      //
//// фиксирует её; повторный на той же частоте заново поднимает шину (recover //
//// нужен для автоповтора Fault::Lcd), на другой частоте — молча игнор.       //
//// Поздний AS5600 не сможет перенастроить TWBR под себя и уронить LCD.       //
//// Все потребители обязаны просить cfg::I2C_BUS_HZ.                          //
////                                                                           //
//// КАЖДОЕ ожидание с таймаутом: оборванный шлейф не вешает программу.          //
//// stop() вызывается на любом пути, включая таймаут — шина не остаётся         //
//// захваченной. recover() расклинивает залипшую SDA девятью клоками.           //
////                                                                           //
//// Транзакции собраны из примитивов detail:: — публичные функции отличаются   //
//// только порядком вызова, дублирования логики нет.                            //
////                                                                           //
//// SDA=A4 (18), SCL=A5 (19). Нужны ВНЕШНИЕ подтяжки 4.7к к VCC: внутренние     //
//// ~30-50к дают вялые фронты на 400 кГц.                                       //
////                                                                           //
//// Блокирующая: байт на 400 кГц = 22.5 мкс, транзакция из 6 байт ~140 мкс.     //
//// Во время протяга шаговика к шине не обращаться.                            //
////////////////////////////////////////////////////////////////////////////////
#pragma once
#include <Arduino.h>
#include <util/twi.h>
#include "GPIO.h"

namespace twi {

constexpr uint8_t  PIN_SDA = 18;                                           // A4
constexpr uint8_t  PIN_SCL = 19;                                           // A5
constexpr uint16_t TMO_US  = 2000;                                         // таймаут одного ожидания
constexpr uint32_t HZ_MAX  = 400000UL;                                     // потолок Fast mode
constexpr uint32_t HZ_MIN  = 10000UL;

namespace detail {

// Фактическая частота шины. 0 = ещё не поднята.
// inline-функция с local static -> одна копия на всю программу (C++11).
// begin() и configuredHz() читают одну переменную, а не две независимых static.
inline uint32_t& busHz() noexcept { static uint32_t hz = 0; return hz; }

// TWBR = (F_CPU/hz - 16) / (2*prescaler). Предделитель подбирается, если
// значение не влезает в 8 бит.
inline bool setSpeed(uint32_t hz) noexcept {
    static const uint8_t  psBits[4] = { 0, 1, 2, 3 };
    static const uint16_t psDiv[4]  = { 1, 4, 16, 64 };
    const uint32_t ratio = F_CPU / hz;
    if (ratio < 16UL) return false;                                        // hz выше возможностей железа
    for (uint8_t i = 0; i < 4; ++i) {
        const uint32_t v = (ratio - 16UL) / (2UL * psDiv[i]);
        if (v <= 255UL) {
            TWSR = psBits[i];
            TWBR = static_cast<uint8_t>(v);
            return true;
        }
    }
    return false;
}

inline bool waitInt() noexcept {
    const uint32_t t0 = micros();
    while (!(TWCR & _BV(TWINT))) {
        if (micros() - t0 > TMO_US) return false;
    }
    return true;
}

inline bool start() noexcept {
    TWCR = _BV(TWINT) | _BV(TWSTA) | _BV(TWEN);
    if (!waitInt()) return false;
    const uint8_t st = TW_STATUS;
    return st == TW_START || st == TW_REP_START;
}

// STOP не выставляет TWINT — ждём исчезновения TWSTO, тоже с таймаутом.
inline void stop() noexcept {
    TWCR = _BV(TWINT) | _BV(TWSTO) | _BV(TWEN);
    const uint32_t t0 = micros();
    while (TWCR & _BV(TWSTO)) {
        if (micros() - t0 > TMO_US) break;
    }
}

inline bool sendByte(uint8_t b) noexcept {
    TWDR = b;
    TWCR = _BV(TWINT) | _BV(TWEN);
    return waitInt();
}

inline bool recvByte(bool ack, uint8_t& out) noexcept {
    TWCR = _BV(TWINT) | _BV(TWEN) | (ack ? _BV(TWEA) : 0);
    if (!waitInt()) return false;
    out = TWDR;
    return true;
}

// SLA+W + байты. Вызывать после start(), stop() ставит вызывающий.
inline bool writeBody(uint8_t addr, const uint8_t* p, uint8_t n) noexcept {
    if (!sendByte(static_cast<uint8_t>(addr << 1))) return false;
    if (TW_STATUS != TW_MT_SLA_ACK) return false;
    for (uint8_t i = 0; i < n; ++i) {
        if (!sendByte(p[i])) return false;
        if (TW_STATUS != TW_MT_DATA_ACK) return false;
    }
    return true;
}

// SLA+R + байты. Последний байт читаем с NACK — иначе ведомый ждёт продолжения.
inline bool readBody(uint8_t addr, uint8_t* p, uint8_t n) noexcept {
    if (!sendByte(static_cast<uint8_t>((addr << 1) | 1U))) return false;
    if (TW_STATUS != TW_MR_SLA_ACK) return false;
    for (uint8_t i = 0; i < n; ++i) {
        const bool last = (static_cast<uint8_t>(i + 1U) == n);
        if (!recvByte(!last, p[i])) return false;
        const uint8_t st = TW_STATUS;
        if (last ? (st != TW_MR_DATA_NACK) : (st != TW_MR_DATA_ACK)) return false;
    }
    return true;
}

} // namespace detail

// Расклинить залипшую SDA: ведомый может держать её, дожидаясь клоков.
// Девять импульсов SCL + корректный STOP. Вызывается до включения TWEN.
inline void recover() noexcept {
    using Sda = gpio::Static<PIN_SDA>;
    using Scl = gpio::Static<PIN_SCL>;

    TWCR = 0;                                                              // TWI отключён, пины наши
    Sda::begin(gpio::Mode::Pullup);
    Scl::set();
    Scl::begin(gpio::Mode::Output);

    for (uint8_t i = 0; i < 9; ++i) {
        Scl::clear(); delayMicroseconds(5);
        Scl::set();   delayMicroseconds(5);
        if (Sda::read()) break;                                            // отпустилась — хватит
    }

    // STOP вручную: SDA low -> high при SCL high
    Sda::clear();
    Sda::begin(gpio::Mode::Output);
    delayMicroseconds(5);
    Scl::set();   delayMicroseconds(5);
    Sda::set();   delayMicroseconds(5);

    Sda::begin(gpio::Mode::Pullup);
    Scl::begin(gpio::Mode::Pullup);
}

// Повторный begin(): шина уже поднята на этой частоте — recover() её
// расклинивает и настройка скорости не меняется (нужно для автоповтора
// Fault::Lcd). Запрос ДРУГОЙ частоты игнорируется молча — сверить можно
// через configuredHz().
inline void begin(uint32_t hz) noexcept {
    if (hz > HZ_MAX) hz = HZ_MAX;
    if (hz < HZ_MIN) hz = HZ_MIN;
    if (detail::busHz() != 0) {
        if (hz != detail::busHz()) return;
        recover();
        if (detail::setSpeed(hz)) TWCR = _BV(TWEN);
        return;
    }
    recover();
    if (!detail::setSpeed(hz)) return;                                     // частота недостижима
    TWCR = _BV(TWEN);
    detail::busHz() = hz;
}

inline uint32_t configuredHz() noexcept { return detail::busHz(); }
inline uint8_t  status()       noexcept { return TW_STATUS; }              // для диагностики

// Есть ли ведомый на адресе. Транзакция START + SLA+W + STOP.
inline bool probe(uint8_t addr) noexcept {
    if (!detail::start()) { detail::stop(); return false; }
    const bool ok = detail::sendByte(static_cast<uint8_t>(addr << 1)) &&
                    (TW_STATUS == TW_MT_SLA_ACK);
    detail::stop();
    return ok;
}

inline bool write(uint8_t addr, const uint8_t* p, uint8_t n) noexcept {
    if (!detail::start()) { detail::stop(); return false; }
    const bool ok = detail::writeBody(addr, p, n);
    detail::stop();
    return ok;
}

inline bool read(uint8_t addr, uint8_t* p, uint8_t n) noexcept {
    if (n == 0) return true;
    if (!detail::start()) { detail::stop(); return false; }
    const bool ok = detail::readBody(addr, p, n);
    detail::stop();
    return ok;
}

// Запись регистра, затем repeated START и чтение — без STOP посередине.
// Так работает AS5600 и большинство I2C-датчиков с адресацией регистров.
inline bool writeRead(uint8_t addr, const uint8_t* w, uint8_t wn,
                      uint8_t* r, uint8_t rn) noexcept {
    if (!detail::start()) { detail::stop(); return false; }
    if (!detail::writeBody(addr, w, wn)) { detail::stop(); return false; }
    if (rn == 0) { detail::stop(); return true; }
    if (!detail::start()) { detail::stop(); return false; }                // repeated START
    const bool ok = detail::readBody(addr, r, rn);
    detail::stop();
    return ok;
}

} // namespace twi //