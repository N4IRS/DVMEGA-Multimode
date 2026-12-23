// Compile-only AVR protocol feasibility harness. No real UART, RF, or GPIO.
#include "Globals.h"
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
#ifndef __AVR__
#include <new>
#include <stdio.h>
#include <vector>
#include "DMRSlotType.h"
static std::vector<uint8_t> capturedBits;
static std::vector<uint8_t> capturedFrame;
#else
inline void* operator new(size_t, void* p) { return p; }
#endif
// One RX and one TX context, never multiple mode objects concurrently.
#define MAX2(a,b) ((a)>(b)?(a):(b))
#define MAX6(a,b,c,d,e,f) MAX2(MAX2(MAX2(a,b),MAX2(c,d)),MAX2(e,f))
constexpr size_t rxSize=MAX6(sizeof(CDStarRX),sizeof(CDMRDMORX),sizeof(CYSFRX),sizeof(CP25RX),sizeof(CNXDNRX),sizeof(CM17RX));
constexpr size_t txSize=MAX6(sizeof(CDStarTX),sizeof(CDMRDMOTX),sizeof(CYSFTX),sizeof(CP25TX),sizeof(CNXDNTX),sizeof(CM17TX));
alignas(CDStarRX) alignas(CDMRDMORX) alignas(CYSFRX) alignas(CP25RX) alignas(CNXDNRX) alignas(CM17RX) static uint8_t rxStorage[rxSize];
alignas(CDStarTX) alignas(CDMRDMOTX) alignas(CYSFTX) alignas(CP25TX) alignas(CNXDNTX) alignas(CM17TX) static uint8_t txStorage[txSize];
static uint8_t frame[217];
static volatile uint32_t bitsOut, digest;
static volatile uint16_t rxFrames, rxLength;
static volatile bool decode;
bool m_tx; uint8_t m_calState; TestIO io; TestSerial serial;
void TestIO::setDecode(bool b){decode=b;}
uint16_t TestIO::getSpace() const{return 256;}
void TestIO::write(uint8_t* b,uint16_t n){m_tx=true;for(uint16_t i=0;i<n;i++){bitsOut++; digest=(digest<<1)^b[i];
#ifndef __AVR__
 capturedBits.push_back(b[i]);
#endif
}}
static void received(const uint8_t* p,uint8_t n){rxFrames++;rxLength=n;
#ifndef __AVR__
 capturedFrame.assign(p,p+n);
#endif
for(uint8_t i=0;i<n;i++)digest=(digest<<1)^p[i];}
#define DATA(name) void TestSerial::name(const uint8_t* p,uint8_t n){received(p,n);}
DATA(writeDStarHeader) DATA(writeDStarData) DATA(writeYSFData) DATA(writeP25Hdr) DATA(writeP25Ldu) DATA(writeNXDNData) DATA(writeM17LinkSetup) DATA(writeM17Stream) DATA(writeM17Packet)
#define LOST(name) void TestSerial::name(){digest++;}
LOST(writeDStarLost) LOST(writeDStarEOT) LOST(writeYSFLost) LOST(writeP25Lost) LOST(writeNXDNLost) LOST(writeM17EOT) LOST(writeM17Lost)
void TestSerial::writeDMRData(bool,const uint8_t* p,uint8_t n){received(p,n);} void TestSerial::writeDMRLost(bool){digest++;}
template<class RX> void feed(RX& r,const uint8_t* data,uint16_t n){for(uint16_t i=0;i<n;i++)for(uint8_t j=0;j<8;j++)r.databit((data[i]&(0x80U>>j))!=0);}
template<class RX,class TX> bool trial(uint8_t len,uint32_t expect){
  auto& r=*new(rxStorage) RX(); auto& t=*new(txStorage) TX();
  r.reset(); feed(r,frame,48); m_tx=true; bitsOut=0;
  if(t.writeData(frame,len)!=0)return false;
  for(uint8_t i=0;i<64;i++)t.process();
  return bitsOut==expect;
}
static bool dstar(){auto& r=*new(rxStorage) CDStarRX();auto& t=*new(txStorage) CDStarTX();r.reset();feed(r,frame,48);m_tx=true;bitsOut=0;if(t.writeHeader(frame,41)!=0||t.writeData(frame,12)!=0||t.writeEOT()!=0)return false;for(uint8_t i=0;i<64;i++)t.process();return bitsOut==(85U+12U+18U)*8U;}
static bool nxdn(){
 auto& r=*new(rxStorage) CNXDNRX(); r.reset(); rxFrames=0; decode=false;
 frame[0]=0xCD;frame[1]=0xF5;frame[2]=0x90;
 feed(r,frame,48);bool passed=rxFrames==1 && rxLength==49 && decode;
 memset(frame,0,sizeof(frame));return trial<CNXDNRX,CNXDNTX>(49,384)&&passed;
}
static bool test(uint8_t i){memset(frame,0,sizeof(frame));switch(i){case 0:return dstar();case 1:return trial<CDMRDMORX,CDMRDMOTX>(34,576);case 2:return trial<CYSFRX,CYSFTX>(121,960);case 3:return trial<CP25RX,CP25TX>(217,1728);case 4:return nxdn();case 5:return trial<CM17RX,CM17TX>(49,384);default:return false;}}
#ifdef __AVR__
volatile uint8_t results[6];
int main(){for(uint8_t i=0;i<6;i++)results[i]=test(i);for(;;){} }
#else
template<class RX> static bool rxTest(const uint8_t* sync,uint8_t syncLen,uint16_t len,uint8_t expected){
 auto& r=*new(rxStorage) RX();r.reset();rxFrames=0;decode=false;memset(frame,0,sizeof(frame));memcpy(frame,sync,syncLen);feed(r,frame,len);return rxFrames==1&&rxLength==expected;
}
static bool dstarLoop(){
 auto& t=*new(txStorage) CDStarTX();auto& r=*new(rxStorage) CDStarRX();r.reset();m_tx=true;capturedBits.clear();rxFrames=0;memset(frame,0,sizeof(frame));
 // CRC-16/X25 on a deterministic 39-byte test payload (not an actual callsign/header).
 for(uint8_t i=0;i<39;i++)frame[i]=uint8_t(i*7+1);uint16_t crc=0xFFFF;
 for(uint8_t i=0;i<39;i++){crc^=frame[i];for(uint8_t j=0;j<8;j++)crc=(crc>>1)^((crc&1)?0x8408:0);}
 crc=~crc;frame[39]=crc&255;frame[40]=crc>>8;
 if(t.writeHeader(frame,41)!=0)return false;for(uint8_t i=0;i<64;i++)t.process();
 for(uint8_t b:capturedBits)r.databit(b!=0);
 return rxFrames==1&&rxLength==41&&capturedFrame.size()==41&&memcmp(capturedFrame.data(),frame,41)==0;
}
static bool dmrSlots(){CDMRSlotType st;uint8_t f[33],c,d;for(uint8_t i=0;i<16;i++)for(uint8_t j=0;j<16;j++){memset(f,0,sizeof(f));st.encode(i,j,f);st.decode(f,c,d);if(c!=i||d!=j)return false;}return true;}
int main(){const char* names[]={"D-STAR","DMR","YSF","P25","NXDN","M17"};int fail=0;for(uint8_t i=0;i<6;i++){capturedBits.clear();bool pass=test(i);printf("%s %s (%lu TX bits)\n",names[i],pass?"PASS":"FAIL",(unsigned long)bitsOut);fail+=!pass;}
 const uint8_t dmrSync[]={0x07,0xf7,0xd5,0xdd,0x57,0xdf,0xd0};
 auto& r=*new(rxStorage) CDMRDMORX();r.reset();rxFrames=0;memset(frame,0,sizeof(frame));memcpy(frame+13,dmrSync,7);feed(r,frame,33);bool dmr=rxFrames==1&&rxLength==34;
 const uint8_t ysfSync[]={0xd4,0x71,0xc9,0x63,0x4d}, p25Sync[]={0x55,0x75,0xf5,0xff,0x77,0xff}, m17Sync[]={0x55,0xf7};
 bool rx[]={dstarLoop(),dmr,rxTest<CYSFRX>(ysfSync,5,120,121),rxTest<CP25RX>(p25Sync,6,99,100),nxdn(),rxTest<CM17RX>(m17Sync,2,48,49)};
 for(uint8_t i=0;i<6;i++){printf("%s synthetic RX %s\n",names[i],rx[i]?"PASS":"FAIL");fail+=!rx[i];}bool slots=dmrSlots();printf("DMR slot type 256 encode/decode pairs %s\n",slots?"PASS":"FAIL");fail+=!slots;
 printf("Host RX arena %zu, TX arena %zu\n",rxSize,txSize);return fail?1:0;}
#endif
