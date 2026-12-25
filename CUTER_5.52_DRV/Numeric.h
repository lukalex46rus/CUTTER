// Numeric.h ////////////////////////////////////////////////////////////////////
//// Числа <-> строки и целочисленная математика. namespace num. ///////////////
//// Без stdio и libm: заменяет snprintf / dtostrf / atof / atoi / sqrtf. //////
////                                                                           //
//// Форматтеры возвращают указатель на КОНЕЦ строки и не пишут '\0' —         //
//// вызывающий ставит терминатор сам. Строка собирается цепочкой:             //
////   char b[17]; char* p = b;                                                //
////   p = putU32(p, len); p = putStr(p, "MM"); *p = 0;                        //
////                                                                           //
//// clamp — функция, а не макрос: аргумент вычисляется ровно один раз.        //
//// Макрос constrain из Arduino.h раскрывается в 3 подстановки.               //
////                                                                           //
//// maxDigitsU32 / maxLenFixed2 дают число "клеточек" для ввода из границ.    //
//// isqrt32 — побитовый корень, 16 итераций, ~15 мкс против ~50 у sqrtf.      //
////////////////////////////////////////////////////////////////////////////////
#pragma once
#include <Arduino.h>
#include <stdint.h>

namespace num {

inline char* putStr(char* p, const char* s) noexcept {
    while (*s) *p++ = *s++;
    return p;
}

inline char* putU32(char* p, uint32_t v) noexcept {
    char tmp[10];                                                          // uint32 max = 10 знаков
    uint8_t n = 0;
    do { tmp[n++] = static_cast<char>('0' + v % 10UL); v /= 10UL; } while (v);
    while (n) *p++ = tmp[--n];                                             // разворот без второго буфера
    return p;
}

// Два знака после точки. Отрицательные поддержаны, хотя в CUTER не встречаются.
inline char* putFixed2(char* p, float v) noexcept {
    if (v < 0.0f) { *p++ = '-'; v = -v; }
    const uint32_t s = static_cast<uint32_t>(v * 100.0f + 0.5f);
    p = putU32(p, s / 100UL);
    *p++ = '.';
    const uint8_t f = static_cast<uint8_t>(s % 100UL);
    *p++ = static_cast<char>('0' + f / 10);
    *p++ = static_cast<char>('0' + f % 10);
    return p;
}

// Разбор: только цифры, ведущие пробелы игнорируются. Пустая строка -> false.
inline bool parseU32(const char* s, uint32_t& out) noexcept {
    while (*s == ' ') ++s;
    uint32_t v = 0;
    bool any = false;
    while (*s >= '0' && *s <= '9') {
        const uint32_t d = static_cast<uint32_t>(*s - '0');
        if (v > 429496729UL || (v == 429496729UL && d > 5UL)) return false; // защита от переполнения
        v = v * 10UL + d;
        any = true;
        ++s;
    }
    if (!any) return false;
    // Хвостовые пробелы допустимы, но после них обязан быть конец строки.
    // "123 456" -> false (два числа), "123 " -> true, "123" -> true.
    while (*s == ' ') ++s;
    if (*s != '\0') return false;
    out = v;
    return true;
}

// Принимает "123", "123.45", ".5". Экспоненту и пробелы внутри — нет.
inline bool parseFloat(const char* s, float& out) noexcept {
    while (*s == ' ') ++s;
    bool neg = false;
    if (*s == '-') { neg = true; ++s; }
    uint32_t ip = 0, fp = 0, div = 1;
    bool any = false;
    while (*s >= '0' && *s <= '9') {
        ip = ip * 10UL + static_cast<uint32_t>(*s - '0');
        if (ip > 1000000UL) return false;
        any = true;
        ++s;
    }
    if (*s == '.') {
        ++s;
        while (*s >= '0' && *s <= '9') {
            if (div < 1000000UL) {
                fp = fp * 10UL + static_cast<uint32_t>(*s - '0');
                div *= 10UL;
            }
            any = true;
            ++s;
        }
    }
    if (!any) return false;
    // Та же семантика: хвостовые пробелы ок, потом только '\0'.
    while (*s == ' ') ++s;
    if (*s != '\0') return false;
    const float v = static_cast<float>(ip) + static_cast<float>(fp) / static_cast<float>(div);
    out = neg ? -v : v;
    return true;
}

template<typename T>
inline T clamp(T v, T lo, T hi) noexcept { return v < lo ? lo : (v > hi ? hi : v); }

// Округление ВНИЗ до степени двойки. Без log() и float: log(8)/log(2) во float
// даёт 2.9999998, усечение превращало 8 в 4.
inline uint8_t pow2Floor(uint16_t v, uint16_t maxV) noexcept {
    uint16_t r = 1;
    while (static_cast<uint32_t>(r) << 1 <= v &&
           static_cast<uint32_t>(r) << 1 <= maxV) r <<= 1;
    return static_cast<uint8_t>(r);
}

// Целочисленный корень, побитовый метод. 16 итераций, ~15 мкс против ~50 у
// sqrtf, и libm не подключается. Проверено: isqrt32(250000) = 500.
inline uint32_t isqrt32(uint32_t x) noexcept {
    uint32_t res = 0;
    uint32_t bit = 1UL << 30;                                              // старшая степень 4
    while (bit > x) bit >>= 2;
    while (bit != 0) {
        if (x >= res + bit) { x -= res + bit; res = (res >> 1) + bit; }
        else                { res >>= 1; }
        bit >>= 2;
    }
    return res;
}

// Максимальное количество десятичных знаков целого числа.
// maxDigitsU32(14000) = 5, maxDigitsU32(180) = 3, maxDigitsU32(0) = 1.
// constexpr, а не просто inline: используется как размер массива (ang.buf)
// и в static_assert на худшую длину собираемой строки.
// Рекурсия вместо цикла — ограничение C++11 на constexpr-функции.
constexpr uint8_t maxDigitsU32(uint32_t v) noexcept {
    return v < 10U ? 1 : static_cast<uint8_t>(1 + maxDigitsU32(v / 10U));
}

// Длина строки putFixed2(hi): целая часть + точка + 2 знака.
// maxLenFixed2(70.0) = 5 ("70.00"), maxLenFixed2(5.0) = 4 ("5.00").
inline uint8_t maxLenFixed2(float hi) noexcept {
    char tmp[16];                                                          // было 12, переполнялось при hi > 999999
    *putFixed2(tmp, hi) = 0;
    uint8_t n = 0;
    while (tmp[n]) ++n;
    return n;
}

} // namespace num //