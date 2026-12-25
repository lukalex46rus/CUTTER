// GPIO.h ///////////////////////////////////////////////////////////////////////
//// Цифровой I/O: AVR / ESP32 / ESP8266 / STM32. namespace gpio, header-only. //
//// Классы: gpio::Pin (runtime), gpio::Static<N> (compile-time),              //
////         gpio::StaticPort<P,B> (только STM32).                             //
////                                                                           //
//// gpio::Static<N>: адрес порта и маска сворачиваются в sbi/cbi при          //
//// компиляции — 1-3 такта, 0 Б RAM, атомарно аппаратно, cli не нужен.        //
//// gpio::Pin: маска из таблицы в RAM, read-modify-write под cli.             //
////                                                                           //
//// Платформенный слой (detail) даёт Handle + примитивы, выше него код общий. //
////////////////////////////////////////////////////////////////////////////////
#pragma once
#include <Arduino.h>
#include <stdint.h>

// При -Os короткий метод иначе остаётся вызовом: call/ret на AVR = +8 тактов
#ifndef FG_INLINE
#define FG_INLINE inline __attribute__((always_inline))
#endif

namespace gpio {

constexpr uint8_t NoPin = 0xFF;
enum class Err  : uint8_t { Ok = 0, BadPin, BadMode, NoInit, Unsupported };
enum class Mode : uint8_t { Input, Pullup, Output, OpenDrain, Analog };

namespace detail {

#if defined(__AVR__)
// ==================================== AVR ====================================
using PortVal = uint8_t;
struct Handle { volatile uint8_t* port; volatile uint8_t* pin; uint8_t mask; };

FG_INLINE Handle idle() noexcept { return Handle{ &PORTB, &PINB, 0 }; }

inline Err resolve(uint8_t n, Handle& h) noexcept {
#if defined(NUM_DIGITAL_PINS)
    if (n >= NUM_DIGITAL_PINS) return Err::BadPin;
#endif
    const uint8_t p = digitalPinToPort(n);
    if (p == NOT_A_PIN) return Err::BadPin;
    h = Handle{ portOutputRegister(p), portInputRegister(p), digitalPinToBitMask(n) };
    return Err::Ok;
}

FG_INLINE bool    read(const Handle& h)     noexcept { return (*h.pin & h.mask) != 0; }
FG_INLINE PortVal readPort(const Handle& h) noexcept { return *h.pin; }

// runtime-маска: read-modify-write должен быть атомарным
FG_INLINE void write(const Handle& h, bool v) noexcept {
    const uint8_t s = SREG;
    noInterrupts();
    if (v) *h.port |= h.mask;
    else   *h.port &= static_cast<uint8_t>(~h.mask);
    SREG = s;
}

// compile-time маска: gcc свернёт в sbi/cbi
FG_INLINE void writeConst(const Handle& h, bool v) noexcept {
    if (v) *h.port |= h.mask;
    else   *h.port &= static_cast<uint8_t>(~h.mask);
}

#if defined(__AVR_ATmega8__) || defined(__AVR_ATmega16__) || \
    defined(__AVR_ATmega32__) || defined(__AVR_ATmega8535__)
FG_INLINE void toggle(const Handle& h) noexcept { write(h, !read(h)); }     // нет PINx-toggle
#else
FG_INLINE void toggle(const Handle& h) noexcept { *h.pin = h.mask; }        // 1 такт, атомарно
#endif

#if defined(__AVR_ATmega328P__) || defined(__AVR_ATmega328__)   || \
    defined(__AVR_ATmega328PB__) || defined(__AVR_ATmega168__) || \
    defined(__AVR_ATmega168P__)
constexpr bool kConstMap = true;
// Nano/Uno: D0..D7 = PD, D8..D13 = PB, D14..D19 (A0..A5) = PC
template<uint8_t N>
FG_INLINE Handle cmap() noexcept {
    static_assert(N <= 19, "gpio::Static<N>: доступны D0..D19");
    return Handle{
        N < 8 ? &PORTD : (N < 14 ? &PORTB : &PORTC),
        N < 8 ? &PIND  : (N < 14 ? &PINB  : &PINC),
        static_cast<uint8_t>(1u << (N < 8 ? N : (N < 14 ? N - 8 : N - 14)))
    };
}
#else
constexpr bool kConstMap = false;
template<uint8_t N> FG_INLINE Handle cmap() noexcept { return idle(); }
#endif

#elif defined(ESP32)
// ================================== ESP32 ====================================
using PortVal = uint32_t;
struct Handle {
    volatile uint32_t* w1ts; volatile uint32_t* w1tc;
    volatile uint32_t* out;  volatile uint32_t* in;
    uint32_t mask;
};
FG_INLINE volatile uint32_t* reg(uint32_t a) noexcept { return reinterpret_cast<volatile uint32_t*>(a); }
#if defined(GPIO_OUT1_W1TS_REG)
constexpr bool kBank1 = true;
#else
constexpr bool kBank1 = false;
#endif
constexpr uint8_t kMaxPin = kBank1 ? 64 : 32;

FG_INLINE Handle idle() noexcept {
    return Handle{ reg(GPIO_OUT_W1TS_REG), reg(GPIO_OUT_W1TC_REG),
                   reg(GPIO_OUT_REG), reg(GPIO_IN_REG), 0 };
}
FG_INLINE Handle mapUnchecked(uint8_t n) noexcept {
    if (n < 32)
        return Handle{ reg(GPIO_OUT_W1TS_REG), reg(GPIO_OUT_W1TC_REG),
                       reg(GPIO_OUT_REG), reg(GPIO_IN_REG), 1UL << n };
#if defined(GPIO_OUT1_W1TS_REG)
    return Handle{ reg(GPIO_OUT1_W1TS_REG), reg(GPIO_OUT1_W1TC_REG),
                   reg(GPIO_OUT1_REG), reg(GPIO_IN1_REG), 1UL << (n - 32) };
#else
    return idle();
#endif
}
inline Err resolve(uint8_t n, Handle& h) noexcept {
    if (n >= kMaxPin) return Err::BadPin;
#if defined(SOC_GPIO_PIN_COUNT)
    if (n >= SOC_GPIO_PIN_COUNT) return Err::BadPin;
#endif
#if defined(GPIO_IS_VALID_GPIO)
    if (!GPIO_IS_VALID_GPIO(n)) return Err::BadPin;                         // пины флеша 6..11
#endif
    h = mapUnchecked(n);
    return Err::Ok;
}
FG_INLINE bool    read(const Handle& h)     noexcept { return (*h.in & h.mask) != 0; }
FG_INLINE PortVal readPort(const Handle& h) noexcept { return *h.in; }
FG_INLINE void write(const Handle& h, bool v) noexcept { *(v ? h.w1ts : h.w1tc) = h.mask; }
FG_INLINE void writeConst(const Handle& h, bool v) noexcept { write(h, v); }
FG_INLINE void toggle(const Handle& h) noexcept { write(h, (*h.out & h.mask) == 0); }
constexpr bool kConstMap = true;
template<uint8_t N> FG_INLINE Handle cmap() noexcept {
    static_assert(N < kMaxPin, "gpio::Static<N>: пин вне диапазона GPIO");
    return mapUnchecked(N);
}

#elif defined(ESP8266)
// ================================= ESP8266 ===================================
using PortVal = uint32_t;
struct Handle { uint32_t mask; };
FG_INLINE Handle idle() noexcept { return Handle{ 0 }; }
inline Err resolve(uint8_t n, Handle& h) noexcept {
    // GPIO16 — RTC-пин (нет GPI/GPOS/GPOC), GPIO6..11 — флеш
    if (n >= 16) return Err::BadPin;
    h = Handle{ 1UL << n };
    return Err::Ok;
}
FG_INLINE bool    read(const Handle& h) noexcept { return (GPI & h.mask) != 0; }
FG_INLINE PortVal readPort(const Handle&) noexcept { return GPI; }
FG_INLINE void write(const Handle& h, bool v) noexcept { if (v) GPOS = h.mask; else GPOC = h.mask; }
FG_INLINE void writeConst(const Handle& h, bool v) noexcept { write(h, v); }
FG_INLINE void toggle(const Handle& h) noexcept { write(h, (GPO & h.mask) == 0); }
constexpr bool kConstMap = true;
template<uint8_t N> FG_INLINE Handle cmap() noexcept {
    static_assert(N < 16, "gpio::Static<N>: доступны GPIO0..GPIO15");
    return Handle{ 1UL << N };
}

#elif defined(STM32_CORE_VERSION)
// ================================== STM32 ====================================
using PortVal = uint32_t;
struct Handle { GPIO_TypeDef* port; uint32_t mask; };
FG_INLINE Handle idle() noexcept { return Handle{ GPIOA, 0 }; }
inline Err resolve(uint8_t n, Handle& h) noexcept {
    if (digitalPinToPinName(n) == NC) return Err::BadPin;
    GPIO_TypeDef* p = digitalPinToPort(n);
    const uint32_t m = digitalPinToBitMask(n);
    if (p == nullptr || m == 0) return Err::BadPin;
    h = Handle{ p, m };
    return Err::Ok;
}
FG_INLINE bool    read(const Handle& h)     noexcept { return (h.port->IDR & h.mask) != 0; }
FG_INLINE PortVal readPort(const Handle& h) noexcept { return h.port->IDR; }
FG_INLINE void write(const Handle& h, bool v) noexcept { h.port->BSRR = v ? h.mask : (h.mask << 16); }
FG_INLINE void writeConst(const Handle& h, bool v) noexcept { write(h, v); }
FG_INLINE void toggle(const Handle& h) noexcept { write(h, (h.port->ODR & h.mask) == 0); }
constexpr bool kConstMap = false;   // индекс пина -> порт берётся из таблицы в flash
template<uint8_t N> FG_INLINE Handle cmap() noexcept { return idle(); }

#else
#error "fastGPIO.h: неподдерживаемая архитектура"
#endif

// ---- общий слой: режимы и инициализация --------------------------------------
inline Err applyMode(uint32_t n, Mode m) noexcept {
    switch (m) {
    case Mode::Input:  pinMode(n, INPUT);        return Err::Ok;
    case Mode::Pullup: pinMode(n, INPUT_PULLUP); return Err::Ok;
    case Mode::Output: pinMode(n, OUTPUT);       return Err::Ok;
    case Mode::OpenDrain:
#if defined(OUTPUT_OPEN_DRAIN)
        pinMode(n, OUTPUT_OPEN_DRAIN); return Err::Ok;
#else
        return Err::Unsupported;
#endif
    case Mode::Analog:
#if defined(INPUT_ANALOG)
        pinMode(n, INPUT_ANALOG); return Err::Ok;
#elif defined(ANALOG)
        pinMode(n, ANALOG); return Err::Ok;
#else
        return Err::Unsupported;
#endif
    }
    return Err::BadMode;
}

// Транзакция: режим и Handle меняются только после всех проверок
inline Err initPin(uint8_t n, Mode m, Handle& h) noexcept {
    Handle t;
    Err e = resolve(n, t);
    if (e != Err::Ok) return e;
#if defined(GPIO_IS_VALID_OUTPUT_GPIO)
    if ((m == Mode::Output || m == Mode::OpenDrain) && !GPIO_IS_VALID_OUTPUT_GPIO(n))
        return Err::BadMode;                                               // ESP32: 34..39 только вход
#endif
    e = applyMode(n, m);
    if (e != Err::Ok) return e;
    h = t;
    return Err::Ok;
}

} // namespace detail

// ---- gpio::Pin: номер пина известен только в рантайме ------------------------
class Pin {
public:
    Pin() noexcept = default;

    Err begin(uint8_t n, Mode m = Mode::Input) noexcept {
        const Err e = detail::initPin(n, m, h_);
        if (e != Err::Ok) return e;
        num_ = n;
        return Err::Ok;
    }
    Err  mode(Mode m) noexcept { return ready() ? detail::applyMode(num_, m) : Err::NoInit; }
    void release() noexcept { h_ = detail::idle(); num_ = NoPin; }
    bool ready()  const noexcept { return num_ != NoPin; }
    uint8_t number() const noexcept { return num_; }
    explicit operator bool() const noexcept { return ready(); }

    FG_INLINE bool read()  const noexcept { return detail::read(h_); }
    FG_INLINE void write(bool v) noexcept { detail::write(h_, v); }
    FG_INLINE void set()   noexcept { detail::write(h_, true); }
    FG_INLINE void clear() noexcept { detail::write(h_, false); }
    FG_INLINE void toggle() noexcept { detail::toggle(h_); }
    FG_INLINE detail::PortVal readPort() const noexcept { return detail::readPort(h_); }

private:
    detail::Handle h_   = detail::idle();
    uint8_t        num_ = NoPin;
};

// ---- gpio::Static<N>: пин известен при компиляции, объектов не создаём -------
template<uint8_t N>
class Static {
    static_assert(detail::kConstMap,
                  "gpio::Static<N>: нет compile-time раскладки, используйте gpio::Pin");
    static FG_INLINE detail::Handle h() noexcept { return detail::cmap<N>(); }
public:
    static Err begin(Mode m = Mode::Input) noexcept {
        detail::Handle t;
        return detail::initPin(N, m, t);
    }
    static FG_INLINE bool read()  noexcept { return detail::read(h()); }
    static FG_INLINE void write(bool v) noexcept { detail::writeConst(h(), v); }
    static FG_INLINE void set()   noexcept { detail::writeConst(h(), true); }
    static FG_INLINE void clear() noexcept { detail::writeConst(h(), false); }
    static FG_INLINE void toggle() noexcept { detail::toggle(h()); }
    static FG_INLINE detail::PortVal readPort() noexcept { return detail::readPort(h()); }
    static constexpr uint8_t number() noexcept { return N; }
};

#if defined(STM32_CORE_VERSION)
// ---- gpio::StaticPort<P,B>: compile-time порт и бит --------------------------
template<GPIO_TypeDef* P, uint8_t B>
class StaticPort {
    static_assert(B < 16, "gpio::StaticPort: бит 0..15");
    static FG_INLINE detail::Handle h() noexcept {
        return detail::Handle{ P, static_cast<uint32_t>(1UL << B) };
    }
public:
    static Err begin(PinName name, Mode m = Mode::Input) noexcept {
        if (digitalPinToPort(name) != P || digitalPinToBitMask(name) != (1UL << B))
            return Err::BadPin;
        return detail::applyMode(name, m);
    }
    static FG_INLINE bool read() noexcept { return detail::read(h()); }
    static FG_INLINE void write(bool v) noexcept { detail::writeConst(h(), v); }
    static FG_INLINE void set()   noexcept { detail::writeConst(h(), true); }
    static FG_INLINE void clear() noexcept { detail::writeConst(h(), false); }
    static FG_INLINE void toggle() noexcept { detail::toggle(h()); }
    static FG_INLINE detail::PortVal readPort() noexcept { return detail::readPort(h()); }
};
#endif

} // namespace gpio //