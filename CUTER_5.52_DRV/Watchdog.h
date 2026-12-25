// Watchdog.h ///////////////////////////////////////////////////////////////////
//// Сторожевой таймер и причина сброса (AVR). Чистый MCU-уровень. /////////////
////                                                                           //
//// ЛОВУШКА, КОТОРУЮ ПРЯЧЕТ МОДУЛЬ: старый загрузчик Arduino Nano не чистит   //
//// MCUSR. После WDT-сброса загрузчик видит флаг WDRF, сам не сбрасывает его  //
//// и уходит в бесконечный цикл ресетов. Лечится обработчиком в секции .init3 //
//// (выполняется до main и до загрузчика): сохраняем MCUSR, чистим, гасим WDT.//
////                                                                           //
//// Побочная польза: cause() даёт диагностику. Можно показать, что предыдущий //
//// сеанс упал по сторожу, а не стартовал нормально.                          //
////                                                                           //
//// weak на обработчике и переменной: если заголовок попадёт в несколько TU,  //
//// линкер оставит одну копию. Для Arduino-скетча (одна TU) это не нужно,     //
//// но не мешает.                                                             //
////////////////////////////////////////////////////////////////////////////////
#pragma once
#include <Arduino.h>
#include <avr/wdt.h>

namespace wdt {
namespace detail {

// .noinit не обнуляется startup-кодом — значение доживает до setup()
uint8_t causeMirror __attribute__((section(".noinit"), weak));

// .init3 выполняется ДО C-runtime (до копирования .data и очистки .bss) и
// вставляется в поток инициализации ПЕРЕД .init4 — без call/ret. Обычная
// C-функция получает эпилог `ret` и уводит MCU на мусорный адрес со стека,
// поэтому только naked + inline asm без возврата (fall-through в .init4).
void captureCause(void) __attribute__((naked, used, weak, section(".init3")));
void captureCause(void) {
    __asm__ __volatile__(
        "in r24, 0x34\n\t"                 // MCUSR
        "sts %[mirror], r24\n\t"           // causeMirror = MCUSR
        "out 0x34, __zero_reg__\n\t"       // MCUSR = 0
        "in r0, 0x3f\n\t"                  // сохранить SREG
        "cli\n\t"
        "wdr\n\t"
        "ldi r24, 0x18\n\t"                // WDCE | WDE
        "sts 0x60, r24\n\t"                // WDTCSR = WDCE | WDE
        "sts 0x60, __zero_reg__\n\t"       // WDTCSR = 0: сторож выключен
        "out 0x3f, r0\n\t"                 // восстановить SREG
        : [mirror] "=m" (causeMirror)
        :
        : "r0", "r24", "memory");
}

} // namespace detail

// Причина последнего сброса — биты WDRF/BORF/PORF/EXTRF
inline uint8_t cause() noexcept { return detail::causeMirror; }

inline bool watchdogReset() noexcept { return (cause() & _BV(WDRF)) != 0; }
inline bool brownOutReset() noexcept { return (cause() & _BV(BORF)) != 0; }
inline bool powerOnReset()  noexcept { return (cause() & _BV(PORF)) != 0; }
inline bool externalReset() noexcept { return (cause() & _BV(EXTRF)) != 0; }

// timeout — WDTO_15MS .. WDTO_8S из avr/wdt.h
inline void enable(uint8_t timeout) noexcept { wdt_enable(timeout); }
inline void feed()    noexcept { wdt_reset(); }
inline void disable() noexcept { wdt_disable(); }

// Намеренная перезагрузка: короткий сторож и ожидание. Возврата нет.
inline void resetNow() noexcept {
    wdt_enable(WDTO_15MS);
    for (;;) { }
}

} // namespace wdt //