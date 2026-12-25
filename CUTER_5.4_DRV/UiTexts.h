// UiTexts.h ////////////////////////////////////////////////////////////////////
//// Строки UI и знакогенератор. namespace txt. /////////////////////////////////
//// Кириллица латинскими похожими буквами + 7 своих глифов.                   //
//// Глифы: \1=Г \2=Д \3=И \4=Л \5=П \6=Ч \7=Ш                                 //
//// Б передаётся как '5' (КАЛИБРОВКА), З как '3' (ЗАМЕР).                     //
////                                                                           //
//// Глифы лежат здесь, а не в Config.h: это данные представления, не числа    //
//// и пины. И не в LcdI2c.h: драйвер HD44780 проектно-нейтрален, кириллица    //
//// внутри сделала бы его специфичным для CUTER.                              //
//// Здесь же описано отображение кода на букву — битмапы его и рисуют.        //
////                                                                           //
//// ЛОВУШКА: после \N нельзя ставить цифру 0..7 — склеится в восьмеричный код.//
//// Все строки ≤16 знаков, длина указана справа — при правке пересчитывать.   //
/////////////////////////////////////////////////////////////////////////////////
#pragma once
#include <stdint.h>

namespace txt {

// Знакогенератор HD44780: коды 1..7. Код 0 не используем — '\0' обрывает
// строку. CGRAM всего 8 ячеек, поэтому больше 7 глифов не поместится;
// проверка на количество стоит в Ui.h рядом с циклом createChar.
constexpr uint8_t GLYPHS[7][8] = {
    {0b11111,0b10000,0b10000,0b10000,0b10000,0b10000,0b10000,0b00000},    // Г \1
    {0b00111,0b01001,0b01001,0b01001,0b01001,0b01001,0b11111,0b10001},    // Д \2
    {0b10001,0b10001,0b10011,0b10101,0b11001,0b10001,0b10001,0b00000},    // И \3
    {0b00011,0b00101,0b01001,0b01001,0b01001,0b01001,0b10001,0b00000},    // Л \4
    {0b11111,0b10001,0b10001,0b10001,0b10001,0b10001,0b10001,0b00000},    // П \5
    {0b10001,0b10001,0b10001,0b01111,0b00001,0b00001,0b00001,0b00000},    // Ч \6
    {0b10101,0b10101,0b10101,0b10101,0b10101,0b10101,0b11111,0b00000},    // Ш \7
};

constexpr char TITLE[]     = "HAPE3A\4O\6KA DRV";     // 15  НАРЕЗАЛОЧКА
constexpr char SETTINGS[]  = "HACTPO\3K\3";           //  9  НАСТРОЙКИ
constexpr char BACK[]      = "HA3A\2";                //  5  НАЗАД
constexpr char PULLEY[]    = "\2\3AMETP BA\4OB";      // 13  ДИАМЕТР ВАЛОВ
constexpr char ANG_DOWN[]  = "Y\1O\4 PE3A";           //  9  УГОЛ РЕЗА
constexpr char ANG_UP[]    = "Y\1O\4 BEPX";           //  9  УГОЛ ВЕРХ
constexpr char TRAVEL[]    = "XO\2 CEPBbI";           // 10  ХОД СЕРВЫ
constexpr char US_MIN[]    = "M\3H \3M\5Y\4bC";       // 11  МИН ИМПУЛЬС
constexpr char US_MAX[]    = "MAKC \3M\5Y\4bC";       // 12  МАКС ИМПУЛЬС
constexpr char USTEP[]     = "M\3KPO\7A\1";           //  8  МИКРОШАГ
constexpr char LENGTH[]    = "\2\4\3HA \5POBO\2A";    // 13  ДЛИНА ПРОВОДА
constexpr char QTY[]       = "KO\4\3\6ECTBO \7T";     // 13  КОЛИЧЕСТВО ШТ
constexpr char CONFIRM[]   = "< OTMEHA|CTAPT >";      // 16  ровно по ширине
constexpr char MM[]        = "MM";                    //  2
constexpr char PCS[]       = "\7T";                   //  2  ШТ
constexpr char PAUSE[]     = "\5AY3A";                //  5  ПАУЗА

constexpr char CAL[]       = "KA\4\3""5POBKA";        // 10  КАЛИБРОВКА
constexpr char MEASURE[]   = "3AMEP MM";              //  8  ЗАМЕР ММ

constexpr char ERR_LCD[]   = "LCD HE OTBETA";         // 13  LCD НЕ ОТВЕТА
constexpr char ERR_KPD[]   = "KPD: PIN";              //  8
constexpr char ERR_DRV[]   = "DRV: PIN";              //  8
constexpr char ERR_EE[]    = "EEPROM: C\5POC";        // 14  СБРОС
constexpr char ERR_WDT[]   = "WDT RESET";             //  9
constexpr char RETRY[]     = ">:RETRY";               //  7

} // namespace txt //