// UiTexts.h ////////////////////////////////////////////////////////////////////
//// Строки UI. namespace txt. Кириллица латинскими похожими + 7 глифов. ///////
//// Глифы: \1=Г \2=Д \3=И \4=Л \5=П \6=Ч \7=Ш (битмапы в cfg::GLYPHS) /////////
//// Б передаётся как '5' (КАЛИБРОВКА), З как '3' (ЗАМЕР).                     //
////                                                                           //
//// ЛОВУШКА: после \N нельзя ставить цифру 0..7 — склеится в восьмеричный код.//
//// Все строки ≤16 знаков, длина указана справа — при правке пересчитывать.   //
////////////////////////////////////////////////////////////////////////////////
#pragma once

namespace txt {

constexpr char TITLE[]     = "HAPE3A\4O\6KA";         // 11  НАРЕЗАЛОЧКА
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

// Калибровка: два новых экрана, третий (ввод диаметра) переиспользует PULLEY
constexpr char CAL[]       = "KA\4\3""5POBKA";          // 10  КАЛИБРОВКА
constexpr char MEASURE[]   = "3AMEP MM";              //  8  ЗАМЕР ММ

// Аварии
constexpr char ERR_LCD[]   = "LCD HE OTBETA";         // 13  LCD НЕ ОТВЕТА
constexpr char ERR_KPD[]   = "KPD: PIN";              //  8
constexpr char ERR_DRV[]   = "DRV: PIN";              //  8
constexpr char ERR_EE[]    = "EEPROM: C\5POC";        // 14  СБРОС
constexpr char ERR_WDT[]   = "WDT RESET";             //  9
constexpr char RETRY[]     = ">:RETRY";               //  7

} // namespace txt //