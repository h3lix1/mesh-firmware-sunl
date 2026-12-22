#pragma once
#include <RadioLib.h>

// Sub-GHz PA table, one entry per dBm from -9 to +22 (RADIOLIB_LR2021_PA_TABLE_LEN entries).
// paVal is TX_POWER in 0.5 dB units.
// +10..+22 dBm come from Semtech's LR2021/22/12 datasheet Rev 2.2, Table 7-19 (915 MHz reference
// design). RadioLib's default table tops out at TX_POWER = 17.5 dBm, so output stops rising above
// ~14 dBm (https://github.com/jgromes/RadioLib/pull/1909). -9..+9 dBm are RadioLib's defaults.
static LR2021PaTableEntry_t lr2021_pa_table_lf[RADIOLIB_LR2021_PA_TABLE_LEN] = {
    {1, 1, 8},  {2, 2, 1},  {2, 2, 3},  {2, 2, 5},  {1, 2, 13}, {2, 1, 13}, // -9..-4
    {2, 2, 11}, {2, 2, 13}, {3, 1, 12}, {1, 1, 18}, {1, 1, 20}, {1, 1, 23}, // -3..+2
    {1, 1, 27}, {1, 1, 33}, {1, 2, 26}, {1, 2, 31}, {1, 3, 27}, {1, 1, 37}, // +3..+8
    {1, 2, 40},                                                             // +9
    {1, 2, 32}, {2, 4, 30}, {4, 2, 30}, {4, 2, 32}, {4, 2, 34}, {4, 5, 34}, // +10..+15
    {7, 3, 34}, {7, 3, 36}, {5, 7, 38}, {5, 7, 40}, {5, 6, 42}, {5, 6, 44}, // +16..+21
    {7, 7, 44},                                                             // +22
};
