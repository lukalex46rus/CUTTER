// Crc8.h ///////////////////////////////////////////////////////////////////////
//// CRC-8 побитовый. namespace crc. Без таблицы — экономит 256 Б flash. ////////
//// Полином 0x07 (CRC-8/ATM), init 0xFF, MSB-first. Совместим с Settings      //
//// EEPROM: тот же алгоритм, что в оригинальном табличном варианте.             //
////                                                                           //
//// Скорость: ~10 тактов на бит, 14 байт данных = ~70 мкс. Для настроек       //
//// (загрузка при старте, запись при сохранении) скорость не критична.         //
////////////////////////////////////////////////////////////////////////////////
#pragma once
#include <stdint.h>

namespace crc {

constexpr uint8_t CRC8_POLY = 0x07;                                        // CRC-8/ATM
constexpr uint8_t CRC8_INIT = 0xFF;

inline uint8_t crc8(const uint8_t* p, uint8_t n, uint8_t init = CRC8_INIT) noexcept {
    uint8_t c = init;
    for (uint8_t i = 0; i < n; ++i) {
        c ^= p[i];
        for (uint8_t j = 0; j < 8; ++j)
            c = (c & 0x80) ? static_cast<uint8_t>((c << 1) ^ CRC8_POLY)
                           : static_cast<uint8_t>(c << 1);
    }
    return c;
}

} // namespace crc //