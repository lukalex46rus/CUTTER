// Version.h ////////////////////////////////////////////////////////////////////
//// Версия сборки из __DATE__/__TIME__. Формат "ГГ.ММДД.ЧЧММ". ////////////////
//// Блоки ММДД и ЧЧММ выводятся как числа без ведущих нулей:                 //
////   9 сен 09:09 -> "26.909.909"   6 окт 12:49 -> "26.1006.1249"             //
////                                                                           //
//// ВАЖНО: ядро arduino:avr компилирует с -std=gnu++11. Здесь только          //
//// C++11-constexpr: одно return-выражение, пустое тело конструктора, все     //
//// поля в списке инициализации. Циклы и локальные массивы в constexpr        //
//// запрещены стандартом до C++14 — поэтому развёрнуто посимвольно.           //
////////////////////////////////////////////////////////////////////////////////
#pragma once
#include <Arduino.h>
#include <stdint.h>

namespace version {
namespace detail {

// __DATE__ = "Mmm dd yyyy" (11 знаков + '\0' = 12). День выровнен пробелом.
constexpr uint8_t monthNum(const char (&d)[12]) {
    return (d[0] == 'J' && d[1] == 'a') ? 1                                  // Jan
         : (d[0] == 'F')                ? 2                                  // Feb
         : (d[0] == 'M' && d[2] == 'r') ? 3                                  // Mar
         : (d[0] == 'A' && d[1] == 'p') ? 4                                  // Apr
         : (d[0] == 'M' && d[2] == 'y') ? 5                                  // May
         : (d[0] == 'J' && d[2] == 'n') ? 6                                  // Jun
         : (d[0] == 'J' && d[2] == 'l') ? 7                                  // Jul
         : (d[0] == 'A' && d[1] == 'u') ? 8                                  // Aug
         : (d[0] == 'S')                ? 9                                  // Sep
         : (d[0] == 'O')                ? 10                                 // Oct
         : (d[0] == 'N')                ? 11                                 // Nov
         :                                12;                                // Dec
}

// "Sep  9" -> d[4]==' ', d[5]=='9';  "Sep 19" -> d[4]=='1', d[5]=='9'
constexpr uint8_t dayNum(const char (&d)[12]) {
    return (d[4] == ' ') ? static_cast<uint8_t>(d[5] - '0')
                         : static_cast<uint8_t>((d[4] - '0') * 10 + (d[5] - '0'));
}

// __TIME__ = "hh:mm:ss" (8 знаков + '\0' = 9). Секунды не используем.
constexpr uint16_t mdNum(const char (&d)[12]) {
    return static_cast<uint16_t>(monthNum(d) * 100 + dayNum(d));
}
constexpr uint16_t hmNum(const char (&t)[9]) {
    return static_cast<uint16_t>(((t[0] - '0') * 10 + (t[1] - '0')) * 100
                               + ((t[3] - '0') * 10 + (t[4] - '0')));
}

constexpr uint8_t mdLen(uint16_t md) { return md >= 1000 ? 4 : 3; }         // 101..1231
constexpr uint8_t hmLen(uint16_t hm) {
    return hm >= 1000 ? 4 : hm >= 100 ? 3 : hm >= 10 ? 2 : 1;               // 0..2359
}
// 2 знака года + 2 точки + блок ММДД + блок ЧЧММ
constexpr uint8_t totalLen(uint16_t md, uint16_t hm) {
    return static_cast<uint8_t>(4 + mdLen(md) + hmLen(hm));
}

constexpr uint16_t pow10(uint8_t e) { return e == 0 ? 1 : e == 1 ? 10 : e == 2 ? 100 : 1000; }
// k-й знак n-значного числа, k=0 — старший
constexpr char digit(uint16_t v, uint8_t k, uint8_t n) {
    return static_cast<char>('0' + (v / pow10(static_cast<uint8_t>(n - 1 - k))) % 10);
}

// Раскладка: [0..1]=год  [2]='.'  [3..3+mdLen)=ММДД  [3+mdLen]='.'  далее ЧЧММ
constexpr char charAt(uint8_t i, const char (&d)[12], const char (&t)[9]) {
    return i == 0                     ? d[9]
         : i == 1                     ? d[10]
         : i == 2                     ? '.'
         : i <  (3 + mdLen(mdNum(d))) ? digit(mdNum(d), static_cast<uint8_t>(i - 3), mdLen(mdNum(d)))
         : i == (3 + mdLen(mdNum(d))) ? '.'
         : i <  totalLen(mdNum(d), hmNum(t))
              ? digit(hmNum(t), static_cast<uint8_t>(i - 4 - mdLen(mdNum(d))), hmLen(hmNum(t)))
         : '\0';
}

struct BuildData {
    char    str[13];                                                       // "26.1231.2359" (12) + '\0'
    uint8_t len;
    constexpr BuildData(const char (&d)[12], const char (&t)[9])
        : str{ charAt(0,d,t),  charAt(1,d,t),  charAt(2,d,t),  charAt(3,d,t),
               charAt(4,d,t),  charAt(5,d,t),  charAt(6,d,t),  charAt(7,d,t),
               charAt(8,d,t),  charAt(9,d,t),  charAt(10,d,t), charAt(11,d,t),
               charAt(12,d,t) },
          len(totalLen(mdNum(d), hmNum(t))) {}
};

} // namespace detail

constexpr detail::BuildData BUILD_DATA{__DATE__, __TIME__};
constexpr const char* BUILD     = &BUILD_DATA.str[0];
constexpr uint8_t     BUILD_LEN = BUILD_DATA.len;

} // namespace version //