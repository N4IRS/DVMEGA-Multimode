#pragma once
#include <stdint.h>
// Protocol integration test only: no GPIO, no ADF7021 register writes, no RF.
void modemFeed(uint8_t byte);
void modemTick();
void modemResetParser();
void modemRxBit(bool bit);
void modemOutput(uint8_t byte);
uint32_t modemBits();
uint32_t modemRxHz();
uint32_t modemTxHz();
uint32_t modemRxReg();
uint32_t modemTxReg();
// Shared decoder/scan control; only foreground may change active mode.
uint8_t modemActiveMode();
uint8_t modemHostMode();
bool modemDecoded();
bool modemCanScan();
uint8_t modemEnabled();
bool modemLowYSF();
bool modemInvertRX();
bool modemInvertTX();
bool modemScanSelect(uint8_t mode);
void modemRxReset();

uint16_t modemRFGeneration();
bool modemRxReady();

bool modemTxPending();
void modemTxAbort();

uint8_t modemTxLevel();
uint8_t modemRFPower();

// Valid status poll event and fail-closed reset to idle on host loss.
void modemHostLost();

#ifdef RX_GPIO_EXPERIMENT
constexpr uint8_t RX_DIAGNOSTICS_COMMAND = 0xD0;
#endif
extern volatile uint16_t int1Edges;
