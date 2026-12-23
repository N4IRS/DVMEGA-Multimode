// Derived protocol layout: MMDVM_HS SerialPort.cpp, GPL-2.0-or-later.
// See LICENCE and original protocol classes for copyright notices.
#include "Globals.h"
#include "modem.h"
#include "rf_profile.h"
#include "DStarRX.h"
#include "DStarTX.h"
#include "DMRDMORX.h"
#include "DMRDMOTX.h"
#include "YSFRX.h"
#include "YSFTX.h"
#include "P25RX.h"
#include "P25TX.h"
#include "NXDNRX.h"
#include "NXDNTX.h"
#include "M17RX.h"
#include "M17TX.h"
#ifdef __AVR__
#include <avr/io.h>
#include <util/atomic.h>
#endif
#if (defined(STOCK_DMR_RX_DIAGNOSTIC) || defined(P25_NXDN_M17_RX_DIAGNOSTIC)) && !defined(RX_ONLY_LAB)
#error The RF receive diagnostic requires the receive-only protocol handler
#endif
#ifdef __AVR__
inline void* operator new(size_t, void* p) { return p; }
#else
#include <new>
#endif
#ifdef TX_BENCH_MODE
constexpr uint8_t benchMode=TX_BENCH_MODE;
#else
constexpr uint8_t benchMode=0;
#endif
constexpr bool buildsMode(uint8_t m){return !benchMode||benchMode==m;}
#define MAX2(a,b) ((a)>(b)?(a):(b))
#define MAX6(a,b,c,d,e,f) MAX2(MAX2(MAX2(a,b),MAX2(c,d)),MAX2(e,f))
constexpr size_t rs=MAX6(sizeof(CDStarRX),sizeof(CDMRDMORX),sizeof(CYSFRX),sizeof(CP25RX),sizeof(CNXDNRX),sizeof(CM17RX));
constexpr size_t ts=MAX6(sizeof(CDStarTX),sizeof(CDMRDMOTX),sizeof(CYSFTX),sizeof(CP25TX),sizeof(CNXDNTX),sizeof(CM17TX));
alignas(CDStarRX) alignas(CDMRDMORX) alignas(CYSFRX) alignas(CP25RX) alignas(CNXDNRX) alignas(CM17RX) static uint8_t rx[rs];
#ifndef RX_ONLY_LAB
alignas(CDStarTX) alignas(CDMRDMOTX) alignas(CYSFTX) alignas(CP25TX) alignas(CNXDNTX) alignas(CM17TX) static uint8_t tx[ts];
#endif
#define R(T) (*reinterpret_cast<T*>(rx))
#define T(TY) (*reinterpret_cast<TY*>(tx))
static uint8_t mode=0, enabled=0, delay=0, color=0;
uint8_t m_calState=0;
volatile uint16_t int1Edges=0;
static bool calTxOn=false, calRekey=false, debugOn=false;
static uint16_t calCount=0;
static uint8_t txLevels[6]={128,128,128,128,128,128}, rfPower=255;
static uint16_t rfGeneration=0;
static bool configured=false, freqSet=false, decoded=false, scanning=false, lowYSF=false, invertRX=false, invertTX=false;
static uint32_t rxHz,txHz,bitCount;
// MMDVM_SET_OFFSETS (0x0E): per-mode RX/TX offsets in Hz, payload order
// D-Star, DMR, YSF, P25, NXDN, M17. Applied on top of the SET_FREQ base
// frequency for the active mode; +-10000 Hz per value.
static int16_t offRx[6]={0,0,0,0,0,0}, offTx[6]={0,0,0,0,0,0};
static uint8_t input[255],pos=0,len=0;
#ifdef HOST_WATCHDOG_TRANSPORT
void transportStatusPoll();
#endif
#ifdef RX_GPIO_EXPERIMENT
void transportDiagnostics();
#endif
#ifdef TX_BENCH_MODE
bool transportArmBenchTX();
void transportCountBenchFrame();
#endif

bool m_tx; TestIO io; TestSerial serial;
// The bit sink only counts bits. It cannot energize a transmitter.
void TestIO::setDecode(bool b){decoded=b;}
#ifdef TX_CLOCK_LAB
uint16_t transportSpace();
void transportWrite(bool);
bool transportBusy();
bool transportAccepting();
bool transportClaimData();
bool transportReleaseData();
#endif
static bool burstBusy(){
#ifdef TX_CLOCK_LAB
 return transportBusy();
#else
 return false;
#endif
}
uint16_t TestIO::getSpace() const{
#ifdef TX_CLOCK_LAB
 return transportSpace();
#else
 return 64;
#endif
}
void TestIO::write(uint8_t* bits,uint16_t n){m_tx=true;bitCount+=n;
#ifdef TX_CLOCK_LAB
 for(uint16_t i=0;i<n;i++)transportWrite(bits[i]!=0);
#else
 (void)bits;
#endif
}
uint32_t modemBits(){return bitCount;}
// ADF7021 register-7 readback (MMDVM_HS ADF7021.cpp, GPL-2.0-or-later).
// SREAD is AVR PD4 (probed on the HR3.27-MM board); ATOMIC_BLOCK keeps the
// main-loop SPI bit-bang disjoint from the RF clock ISR. Used by RSSICAL and
// by the receive handlers when the host requests RSSI frames.
uint16_t TestIO::readRSSI(){
#ifdef __AVR__
 uint16_t w=0U;
 ATOMIC_BLOCK(ATOMIC_RESTORESTATE){
  PORTB&=uint8_t(~(_BV(PB2)|_BV(PB3)));PORTD&=uint8_t(~_BV(PD7));
  for(uint8_t i=0;i<9U;i++){
   if(0x0147UL&(0x100UL>>i))PORTB|=_BV(PB2);else PORTB&=uint8_t(~_BV(PB2));
   PORTD|=_BV(PD7);PORTD&=uint8_t(~_BV(PD7));
  }
  PORTB&=uint8_t(~_BV(PB2));PORTB|=_BV(PB3);
  PORTD|=_BV(PD7);PORTD&=uint8_t(~_BV(PD7));
  for(uint8_t i=0;i<16U;i++){
   PORTD|=_BV(PD7);
   w=uint16_t((w<<1)|((PIND&_BV(PD4))?1U:0U));
   PORTD&=uint8_t(~_BV(PD7));
  }
  PORTD|=_BV(PD7);PORTD&=uint8_t(~_BV(PD7));
  PORTB&=uint8_t(~_BV(PB3));
 }
 uint8_t rbc=w&0x7fU,gc=(w>>7)&0x0fU;
 uint8_t corr=gc==0U?86U:(gc==4U?58U:(gc==5U?38U:(gc==6U?24U:0U)));
 return uint16_t(130U-(rbc+corr)/2U);
#else
 return 100U;
#endif
}
static uint8_t offSlot(uint8_t m){return (m>=1U&&m<=5U)?uint8_t(m-1U):(m==7U?5U:0xFFU);}
static uint32_t shifted(uint32_t base,int16_t off){
 if(off==0)return base;
 int32_t f=int32_t(base)+int32_t(off);
 if(f<420000000L||f>450000000L)return base;   // stay inside the verified UHF band
 return uint32_t(f);
}
uint32_t modemRxHz(){uint8_t s=offSlot(mode);return s==0xFFU?rxHz:shifted(rxHz,offRx[s]);}
uint32_t modemTxHz(){uint8_t s=offSlot(mode);return s==0xFFU?txHz:shifted(txHz,offTx[s]);}
uint32_t modemRxReg(){uint32_t w=0U;return uhfReg0(modemRxHz(),true,w)?w:0U;}
uint32_t modemTxReg(){uint32_t w=0U;return uhfReg0(modemTxHz(),false,w)?w:0U;}
static void emit(uint8_t cmd,const uint8_t* p,uint8_t n){modemOutput(0xe0);modemOutput(n+3);modemOutput(cmd);for(uint8_t i=0;i<n;i++)modemOutput(p[i]);}
static void debug3(const char* s,int16_t a,int16_t b){
 uint8_t p[22];
 for(uint8_t i=0U;i<18U;i++)p[i]=pgm_read_byte(s+i);
 p[18]=uint8_t(a>>8);p[19]=uint8_t(a);p[20]=uint8_t(b>>8);p[21]=uint8_t(b);
 emit(0xf3U,p,22U);
}
static const char DBG_INT[] PROGMEM="Counter INT1/INT2:";
static void calTick(){
 if(m_calState!=STATE_RSSICAL&&m_calState!=STATE_INTCAL)return;
 if(++calCount<32000U)return;
 calCount=0U;
 if(m_calState==STATE_RSSICAL){
  uint16_t r=io.readRSSI();
  uint8_t b[6]={uint8_t(r>>8),uint8_t(r),uint8_t(r>>8),uint8_t(r),uint8_t(r>>8),uint8_t(r)};
  emit(0x09U,b,6U);
 }else{
  uint16_t c;
#ifdef __AVR__
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE){c=int1Edges;int1Edges=0;}
#else
  c=int1Edges;int1Edges=0;
#endif
  if(debugOn)debug3(DBG_INT,int16_t(c>>1),0);
 }
}
#define DATA(name,cmd) void TestSerial::name(const uint8_t* p,uint8_t n){emit(cmd,p,n);}
DATA(writeDStarHeader,0x10) DATA(writeDStarData,0x11) DATA(writeYSFData,0x20) DATA(writeP25Hdr,0x30) DATA(writeP25Ldu,0x31) DATA(writeNXDNData,0x40) DATA(writeM17LinkSetup,0x45) DATA(writeM17Stream,0x46) DATA(writeM17Packet,0x47)
#define LOST(name,cmd) void TestSerial::name(){emit(cmd,nullptr,0);}
LOST(writeDStarLost,0x12) LOST(writeDStarEOT,0x13) LOST(writeYSFLost,0x21) LOST(writeP25Lost,0x32) LOST(writeNXDNLost,0x41) LOST(writeM17EOT,0x49) LOST(writeM17Lost,0x48)
void TestSerial::writeDMRData(bool slot2,const uint8_t* p,uint8_t n){emit(slot2?0x1a:0x18,p,n);} void TestSerial::writeDMRLost(bool slot2){emit(slot2?0x1b:0x19,nullptr,0);}
static uint8_t mask(uint8_t m){return (m>=1&&m<=5)?uint8_t(1U<<(m-1)):(m==7?0x40:0);}
static bool allowed(uint8_t m,uint8_t e){return m==0||(mask(m)&e)!=0;}
static bool isCal(uint8_t m){return m==STATE_DMRCAL||m==STATE_DSTARCAL||m==STATE_DMRDMO1K||m==STATE_RSSICAL||m==STATE_INTCAL;}
static bool pending(){
#ifdef RX_ONLY_LAB
 return false;
#else
 switch(mode){case 1:return buildsMode(1)&&T(CDStarTX).pending();case 2:return buildsMode(2)&&T(CDMRDMOTX).pending();case 3:return buildsMode(3)&&T(CYSFTX).pending();case 4:return buildsMode(4)&&T(CP25TX).pending();case 5:return buildsMode(5)&&T(CNXDNTX).pending();case 7:return buildsMode(7)&&T(CM17TX).pending();default:return false;}
#endif
}
#ifdef RX_ONLY_LAB
#define INIT(RX,TX) new(rx) RX();R(RX).reset()
#else
#define INIT(RX,TX) new(rx) RX();new(tx) TX();R(RX).reset();T(TX).setTXDelay(delay)
#endif
bool modemTxPending(){return pending();}
static bool txBusy(){return pending()||m_tx;}
static void select(uint8_t m){++rfGeneration;scanning=false;mode=m;m_tx=false;decoded=false;switch(m){case 1: if(buildsMode(1)){INIT(CDStarRX,CDStarTX);}break;case 2: if(buildsMode(2)){INIT(CDMRDMORX,CDMRDMOTX);R(CDMRDMORX).setColorCode(color);}break;case 3: if(buildsMode(3)){INIT(CYSFRX,CYSFTX);}break;case 4: if(buildsMode(4)){INIT(CP25RX,CP25TX);}break;case 5: if(buildsMode(5)){INIT(CNXDNRX,CNXDNTX);}break;case 7: if(buildsMode(7)){INIT(CM17RX,CM17TX);}break;}}
uint8_t modemActiveMode(){return mode;}
uint16_t modemRFGeneration(){return rfGeneration;}
bool modemRxReady(){return configured&&freqSet&&mode!=0;}
uint8_t modemHostMode(){return scanning&&!decoded?0:mode;}
bool modemDecoded(){return decoded;}
bool modemCanScan(){return configured&&freqSet&&!decoded&&!pending()&&!m_tx&&(mode==0||scanning);}
uint8_t modemEnabled(){return enabled;}
bool modemLowYSF(){return lowYSF;}
bool modemInvertRX(){return invertRX;}
bool modemInvertTX(){return invertTX;}
uint8_t modemTxLevel(){return mode==7?txLevels[5]:(mode>=1&&mode<=5?txLevels[mode-1]:0);}
uint8_t modemRFPower(){return rfPower;}
bool modemScanSelect(uint8_t m){if(!modemCanScan()||!m||!allowed(m,enabled))return false;select(m);scanning=true;return true;}
void modemRxReset(){bool was=scanning;uint8_t m=mode; if(!pending()&&!m_tx){if(decoded){switch(m){case 1:serial.writeDStarLost();break;case 2:serial.writeDMRLost(true);break;case 3:serial.writeYSFLost();break;case 4:serial.writeP25Lost();break;case 5:serial.writeNXDNLost();break;case 7:serial.writeM17Lost();break;}}select(m);scanning=was;}}
void modemTick(){
#ifndef RX_ONLY_LAB
 switch(mode){case 1:if(buildsMode(1))T(CDStarTX).process();break;case 2:if(buildsMode(2))T(CDMRDMOTX).process();break;case 3:if(buildsMode(3))T(CYSFTX).process();break;case 4:if(buildsMode(4))T(CP25TX).process();break;case 5:if(buildsMode(5))T(CNXDNTX).process();break;case 7:if(buildsMode(7))T(CM17TX).process();break;}if(!pending()
#ifdef TX_CLOCK_LAB
 &&!transportBusy()
#endif
 )m_tx=false;
#endif
 calTick();
}
void modemTxAbort(){bool was=scanning;uint8_t m=mode;select(m);scanning=was;
#ifndef RX_ONLY_LAB
 if(calRekey&&m==2){calRekey=false;T(CDMRDMOTX).calStart(calTxOn);}
#endif
}
void modemHostLost(){m_calState=0;calTxOn=false;calRekey=false;select(0);modemResetParser();}
void modemRxBit(bool b){if(m_tx)return;switch(mode){case 1:if(buildsMode(1))R(CDStarRX).databit(b);break;case 2:if(buildsMode(2))R(CDMRDMORX).databit(b);break;case 3:if(buildsMode(3))R(CYSFRX).databit(b);break;case 4:if(buildsMode(4))R(CP25RX).databit(b);break;case 5:if(buildsMode(5))R(CNXDNRX).databit(b);break;case 7:if(buildsMode(7))R(CM17RX).databit(b);break;}}
static uint8_t space(uint8_t m){
#ifdef RX_ONLY_LAB
 (void)m;return 0;
#else
#ifdef TX_CLOCK_LAB
if(!transportAccepting())return 0;
#endif
if(!(enabled&mask(m))||!configured||!freqSet)return 0;
if(modemHostMode()!=0&&mode!=m)return 0;
if(modemHostMode()==0){switch(m){case 1:return 10;case 2:return 12;case 3:return 4;case 4:return 3;case 5:case 7:return 9;}}switch(m){case 1:return T(CDStarTX).getSpace();case 2:return T(CDMRDMOTX).getSpace();case 3:return T(CYSFTX).getSpace();case 4:return T(CP25TX).getSpace();case 5:return T(CNXDNTX).getSpace();case 7:return T(CM17TX).getSpace();}return 0;
#endif
}
static void status(){
#ifdef HOST_WATCHDOG_TRANSPORT
 transportStatusPoll();
#endif
 uint8_t p[11]={uint8_t((enabled&0x1f)|((enabled&0x40)?0x80:0)),modemHostMode(),uint8_t(m_tx),space(1),0,space(2),space(3),space(4),space(5),0,space(7)};emit(1,p,11);}
static void version(){
#if defined(MULTIMODE_BENCH)
 static const char desc[] PROGMEM="MMDVM_HS DVMEGA HR3.27-MM MULTIMODE BENCH";
#elif defined(MULTIMODE_HOST)
 static const char desc[] PROGMEM="MMDVM_HS-DVMEGA HR3.27-MM MULTIMODE HOST ModeOffsets";
#elif defined(DMR_LIVE_BENCH)
 static const char desc[] PROGMEM="MMDVM_HS DVMEGA HR3.27-MM DMR LIVE BENCH";
#elif defined(TX_BENCH_MODE) && TX_BENCH_MODE==2
 static const char desc[] PROGMEM="MMDVM_HS DVMEGA HR3.27-MM DMR TX BENCH";
#elif defined(M17_LIVE_BENCH)
 static const char desc[] PROGMEM="MMDVM_HS DVMEGA HR3.27-MM M17 LIVE BENCH";
#elif defined(YSF_LIVE_BENCH)
 static const char desc[] PROGMEM="MMDVM_HS DVMEGA HR3.27-MM YSF LIVE BENCH";
#elif defined(DSTAR_LIVE_BENCH)
 static const char desc[] PROGMEM="MMDVM_HS DVMEGA HR3.27-MM D-STAR LIVE BENCH";
#elif defined(NXDN_LIVE_BENCH)
 static const char desc[] PROGMEM="MMDVM_HS DVMEGA HR3.27-MM NXDN LIVE BENCH";
#elif defined(P25_LIVE_BENCH)
 static const char desc[] PROGMEM="MMDVM_HS DVMEGA HR3.27-MM P25 LIVE BENCH";
#elif defined(TX_BENCH_MODE) && TX_BENCH_MODE==4
 static const char desc[] PROGMEM="MMDVM_HS DVMEGA HR3.27-MM P25 TX BENCH";
#elif defined(STOCK_DMR_RX_DIAGNOSTIC)
 static const char desc[] PROGMEM="MMDVM_HS DVMEGA HR3.27-MM DMR RX DIAG";
#elif defined(P25_NXDN_M17_RX_DIAGNOSTIC)
 static const char desc[] PROGMEM="MMDVM_HS DVMEGA HR3.27-MM P25 NXDN M17 RX DIAG";
#elif defined(UART_ONLY_DIAGNOSTIC)
 static const char desc[] PROGMEM="MMDVM_HS DVMEGA HR3.27-MM UART DIAG";
#else
 static const char desc[] PROGMEM="MMDVM_HS AVR LAB - NOT FOR FLASH";
#endif
 modemOutput(0xe0);modemOutput(sizeof(desc)+3);modemOutput(0);modemOutput(1);
 for(uint8_t i=0;i<sizeof(desc)-1;i++)modemOutput(pgm_read_byte(desc+i));
}
static void ack(uint8_t c,uint8_t e){uint8_t p[2]={c,e};emit(e?0x7f:0x70,p,e?2:1);}
static uint32_t le(const uint8_t*p){return uint32_t(p[0])|(uint32_t(p[1])<<8)|(uint32_t(p[2])<<16)|(uint32_t(p[3])<<24);}
static uint8_t config(const uint8_t*p,uint8_t n){
 bool cal=isCal(p[3]);
 if(n<23||p[2]>50||p[6]>15||(p[1]&~0x5f)||!(cal||allowed(p[3],p[1])))return 4;
 if(!(p[0]&0x80)&&!cal)return 6;
 bool calSession=isCal(m_calState);
 bool keyedReq=(p[3]==STATE_DMRCAL||p[3]==STATE_DMRDMO1K);
 bool keyedSession=(m_calState==STATE_DMRCAL||m_calState==STATE_DMRDMO1K);
 if(txBusy()&&!(keyedSession&&keyedReq))return 5;
 // A decoded call only locks out a mode change; MMDVMCal's DMR BER/sweep
 // reconfigures the same mode while receiving.
 if(decoded&&!(calSession||cal)&&p[3]!=mode)return 5;
#if defined(TX_BENCH_MODE) && TX_BENCH_MODE != 0
 if(p[3]!=0&&p[3]!=benchMode)return 4;
 enabled=p[1]&mask(benchMode);
 delay=benchMode==2?0:p[2];
#else
 enabled=p[1];delay=p[2];
#endif
 color=p[6];lowYSF=p[0]&8;invertRX=p[0]&1;invertTX=p[0]&2;debugOn=(p[0]&0x10)!=0;
 txLevels[0]=p[9];txLevels[1]=p[10];txLevels[2]=p[11];txLevels[3]=p[12];txLevels[4]=p[15];txLevels[5]=p[21];
 configured=true;
 if(p[3]==STATE_DMRCAL||p[3]==STATE_DMRDMO1K){
#ifndef RX_ONLY_LAB
  m_calState=p[3];
  if(txBusy()&&burstBusy()){
   calRekey=true;T(CDMRDMOTX).calStop();
  }else{
   select(2);T(CDMRDMOTX).calStart(calTxOn);
  }
#else
  select(0);
#endif
 }else if(p[3]==STATE_RSSICAL||p[3]==STATE_INTCAL){
#ifndef RX_ONLY_LAB
  m_calState=p[3];calTxOn=false;calRekey=false;calCount=0;int1Edges=0;select(2);
#else
  select(0);
#endif
 }else if(p[3]==STATE_DSTARCAL){
  m_calState=0;calTxOn=false;calRekey=false;select(0);
 }else{
  m_calState=0;calTxOn=false;calRekey=false;select(p[3]);
 }
 return 0;
}
static uint8_t freq(const uint8_t*p,uint8_t n){
 if(n<9)return 4;
 uint32_t r=le(p+1),t=le(p+5);uint32_t w;
 if(t!=r||!uhfReg0(r,true,w)||!uhfReg0(t,false,w))return 4;
 bool keyedCal=(m_calState==STATE_DMRCAL||m_calState==STATE_DMRDMO1K);
 // MMDVMCal's DMR BER/sweep retunes while the receiver is decoding.
 if(txBusy()&&!isCal(m_calState))return 5;
 rfPower=n>=10?p[9]:255;rxHz=r;txHz=t;freqSet=true;
#ifndef RX_ONLY_LAB
 if(keyedCal&&txBusy()&&burstBusy()){calRekey=true;T(CDMRDMOTX).calStop();return 0;}
#endif
 bool was=scanning;select(mode);scanning=was;
#ifndef RX_ONLY_LAB
 if(keyedCal)T(CDMRDMOTX).calStart(calTxOn);
#endif
 return 0;
}
#ifndef RX_ONLY_LAB
static uint8_t modeFor(uint8_t c){
 if(c==0x10U||c==0x11U||c==0x13U)return 1U;
 if(c==0x18U||c==0x1AU)return 2U;
 if(c==0x20U)return 3U;
 if(c==0x30U||c==0x31U)return 4U;
 if(c==0x40U)return 5U;
 if(c==0x45U||c==0x46U||c==0x47U||c==0x49U)return 7U;
 return 0U;
}

static uint8_t data(uint8_t c,const uint8_t*p,uint8_t n){
#ifdef TX_CLOCK_LAB
 if(!transportAccepting())return 5;
#endif
 uint8_t m=modeFor(c);if(!m||!configured||!freqSet||!allowed(m,enabled)||(modemHostMode()&&mode!=m)||decoded)return 2;if(c==0x18)return 2;
#ifdef TX_CLOCK_LAB
 if(!transportClaimData())return 5;
#endif
 bool idle=modemHostMode()==0;if(idle)select(m);uint8_t e=2;switch(m){case 1:if(buildsMode(1))e=c==0x10?T(CDStarTX).writeHeader(p,n):c==0x11?T(CDStarTX).writeData(p,n):n?4:T(CDStarTX).writeEOT();break;case 2:if(buildsMode(2))e=T(CDMRDMOTX).writeData(p,n);break;case 3:if(buildsMode(3))e=T(CYSFTX).writeData(p,n);break;case 4:if(buildsMode(4))e=T(CP25TX).writeData(p,n);break;case 5:if(buildsMode(5))e=T(CNXDNTX).writeData(p,n);break;case 7:if(buildsMode(7))e=T(CM17TX).writeData(p,n);break;}if(e&&idle)select(0);
#ifdef TX_BENCH_MODE
 if(!e)transportCountBenchFrame();
#endif
#ifdef TX_CLOCK_LAB
 if(!transportReleaseData())return 5;
#endif
 return e;}
// MMDVM_CAL_DATA (0x08): transmit on/off for the DMR calibration states.
// Only STATE_DMRCAL is implemented: one 0/1 byte, 1 keys the 1.2 kHz pattern
// (or carrier at TX level 0) and 0 stops it. Any reconfiguration while keyed
// is deferred until the current burst drains (config()/freq()).
static uint8_t calData(const uint8_t*p,uint8_t n){
 if(m_calState==STATE_INTCAL||m_calState==STATE_RSSICAL)return 0;
 if((m_calState!=STATE_DMRCAL&&m_calState!=STATE_DMRDMO1K)||mode!=2||n!=1||p[0]>1)return 4;
 calTxOn=p[0]==1;T(CDMRDMOTX).calStart(calTxOn);
 return 0;
}
#endif
// MMDVM_SET_OFFSETS (0x0E): six pairs of signed 16-bit little-endian RX/TX
// offsets in Hz, in mode order D-Star, DMR, YSF, P25, NXDN, M17. Each within
// +-10000 Hz. Stored per mode and added to the SET_FREQ base frequency while
// that mode is active; extra payload bytes are ignored. If the radio is idle
// and not transmitting, the next loop retunes to the new effective frequency.
static uint8_t setOffsets(const uint8_t*p,uint8_t n){
 static const int16_t LIM=10000;
 if(n<24)return 4;
 for(uint8_t i=0;i<6;i++){
  int16_t rx=int16_t(uint16_t(p[4U*i])|(uint16_t(p[4U*i+1U])<<8));
  int16_t tx=int16_t(uint16_t(p[4U*i+2U])|(uint16_t(p[4U*i+3U])<<8));
  if(rx<-LIM||rx>LIM||tx<-LIM||tx>LIM)return 4;
 }
 for(uint8_t i=0;i<6;i++){
  offRx[i]=int16_t(uint16_t(p[4U*i])|(uint16_t(p[4U*i+1U])<<8));
  offTx[i]=int16_t(uint16_t(p[4U*i+2U])|(uint16_t(p[4U*i+3U])<<8));
 }
 if(configured&&freqSet&&!txBusy()&&!decoded)++rfGeneration;
 return 0;
}
static void dispatch(){uint8_t c=input[2],n=len-3;const uint8_t*p=input+3;uint8_t e=0;switch(c){case 0:if(n)ack(c,4);else version();return;case 1:if(n)ack(c,4);else status();return;case 2:e=config(p,n);break;case 3:if(n!=1||!configured||!allowed(p[0],enabled))e=4;else if(p[0]!=mode){if(txBusy()||decoded)e=5;else{m_calState=0;calTxOn=false;calRekey=false;select(p[0]);}}else if(p[0])scanning=false;break;case 4:e=freq(p,n);break;
#ifndef RX_ONLY_LAB
 case 0x08:e=calData(p,n);break;
#endif
 case 0x0E:e=setOffsets(p,n);break;
 case 0x1C:break;   // MMDVM_DMR_SHORTLC: simplex hotspot has no trunking TX path; ACK and ignore
 case 0x80:break;   // MMDVM_SERIAL_DATA (Nextion pass-through): no screen here; ACK and discard
 case 0x90:case 0x91:return;
#ifdef RX_GPIO_EXPERIMENT
 case RX_DIAGNOSTICS_COMMAND:if(n)ack(c,4);else transportDiagnostics();return;
#endif
#ifdef TX_BENCH_MODE
 case 0xD1:e=n?4:transportArmBenchTX()?0:5;break;
#endif
 default:
#ifdef RX_ONLY_LAB
 e=2;
#else
 e=data(c,p,n);
#endif
 if(e)ack(c,e);
 return;}ack(c,e);}
void modemResetParser(){pos=0;len=0;}
void modemFeed(uint8_t b){if(!pos){if(b==0xe0){input[0]=b;pos=1;}return;}if(pos==1){if(b<3){modemResetParser();return;}len=b;input[1]=b;pos=2;return;}input[pos++]=b;if(pos==len){dispatch();modemResetParser();}}
