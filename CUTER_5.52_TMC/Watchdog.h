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

// .init3 выполняется до C-runtime (до инициализации .data/.bss).
// НЕ используем __attribute__((naked)): wdt_disable() при -O0 генерирует
// call из naked-функции без сохранения регистров → UB. Обычная функция
// с section(".init3") безопасна при любой оптимизации; пролог/эпилог
// добавляют ~10 Б, но код корректен.
void captureCause(void) __attribute__((used, weak, section(".init3")));
void captureCause(void) {
    causeMirror = MCUSR;
    MCUSR = 0;
    wdt_disable();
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