#pragma once
#include "Arduino.h"
#include "Config.h"
#include "Debug.h"
extern bool m_tx;
class TestIO { public: void setDecode(bool); uint16_t getSpace() const; void write(uint8_t*,uint16_t); uint16_t readRSSI(); };
extern TestIO io;
class TestSerial { public:
void writeDStarHeader(const uint8_t*,uint8_t);
void writeDStarData(const uint8_t*,uint8_t);
void writeYSFData(const uint8_t*,uint8_t);
void writeP25Hdr(const uint8_t*,uint8_t);
void writeP25Ldu(const uint8_t*,uint8_t);
void writeNXDNData(const uint8_t*,uint8_t);
void writeM17LinkSetup(const uint8_t*,uint8_t);
void writeM17Stream(const uint8_t*,uint8_t);
void writeM17Packet(const uint8_t*,uint8_t);
void writeDStarLost();
void writeDStarEOT();
void writeYSFLost();
void writeP25Lost();
void writeNXDNLost();
void writeM17EOT();
void writeM17Lost();
void writeDMRData(bool,const uint8_t*,uint8_t); void writeDMRLost(bool);
}; extern TestSerial serial;
// MMDVMCal calibration states implemented: DMRCAL (1.2 kHz deviation/carrier),
// DMRDMO1K (DMR simplex 1031 Hz), RSSICAL, INTCAL and DSTARCAL init.
constexpr uint8_t STATE_DMRDMO1K=92; constexpr uint8_t STATE_RSSICAL=96;
constexpr uint8_t STATE_DMRCAL=98; constexpr uint8_t STATE_DSTARCAL=99;
constexpr uint8_t STATE_INTCAL=100;
extern uint8_t m_calState;
