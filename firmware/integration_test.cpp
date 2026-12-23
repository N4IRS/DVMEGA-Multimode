#include "modem.h"
#include "rf_profile.h"
#include "scan.h"
#ifndef __AVR__
#include <vector>
#include <cassert>
#include <cstdio>
#include <cstring>
extern uint8_t m_calState;
static std::vector<uint8_t> output;
void modemOutput(uint8_t b){output.push_back(b);}
static void send(uint8_t c,const std::vector<uint8_t>&p={}){output.clear();modemFeed(0xe0);modemFeed(p.size()+3);modemFeed(c);for(auto b:p)modemFeed(b);}
static void ack(uint8_t c){assert((output==std::vector<uint8_t>{0xe0,4,0x70,c}));}
static void nak(uint8_t c,uint8_t e){assert((output==std::vector<uint8_t>{0xe0,5,0x7f,c,e}));}
static void status(uint8_t m){send(1);assert(output.size()==14&&output[0]==0xe0&&output[1]==14&&output[2]==1&&output[4]==m&&output[3]==0x9f&&output[12]==0);}
static void drain(){for(int i=0;i<3000;i++)modemTick();}
static void test(){
 for(uint32_t hz=420000000;hz<=450000000;hz+=125){for(int rx=0;rx<2;rx++){uint32_t word;assert(uhfReg0(hz,rx,word));uint64_t scaled=(uint64_t(hz)-(rx?100000:0))*32768;uint32_t q=(scaled+3686400)/7372800;assert(((word>>4)&0x7fffff)==q);assert((word>>27)==(rx?3U:2U));}}
 uint32_t invalid=0;assert(!uhfReg0(419999999,false,invalid));assert(!uhfReg0(450000001,true,invalid));puts("480002 offline UHF divider test cases PASS");
 send(0);assert(output.size()==output[1]&&output[3]==1);send(0,{1});nak(0,4);
 for(int i=0;i<3;i++){modemFeed(0xe0);modemFeed(i);send(0);assert(output[3]==1);}
 modemFeed(0xe0);modemFeed(255);modemFeed(0x90);for(int i=0;i<252;i++)modemFeed(0xe0);send(0);assert(output[3]==1);
 modemFeed(0xe0);modemFeed(100);modemFeed(1);modemResetParser();send(0);assert(output[3]==1);
 std::vector<uint8_t> cfg(23);cfg[1]=0x5f;cfg[6]=1;send(2,cfg);nak(2,6);cfg[0]=0x83;send(2,cfg);ack(2);assert(modemInvertRX()&&modemInvertTX());status(0);assert(output[13]==0);
 std::vector<uint8_t> f(9);uint32_t hz=433450300;for(int i=0;i<4;i++)f[1+i]=f[5+i]=hz>>(i*8);send(4,f);ack(4);assert(modemRxHz()==hz&&modemTxHz()==hz);f[5]^=1;send(4,f);nak(4,4);assert(modemTxHz()==hz);f[5]^=1;
 status(0);assert(output[13]==9&&output[10]==3);send(3,{6});nak(3,4);send(0x50,{0});nak(0x50,2);send(0x40,{0});nak(0x40,4);status(0);
 const uint8_t modes[]={1,2,3,4,5,7},cmds[]={0x10,0x1a,0x20,0x31,0x40,0x45},sizes[]={41,34,121,217,49,49};
 for(int i=0;i<6;i++){auto before=modemBits();send(cmds[i],std::vector<uint8_t>(sizes[i]));assert(output.empty());status(modes[i]);send(3,{0});nak(3,5);send(4,f);nak(4,5);drain();assert(modemBits()>before);status(modes[i]);assert(output[5]==0);send(3,{0});ack(3);status(0);printf("mode %u host TX / busy switch / drain PASS\n",modes[i]);}
 send(3,{5});ack(3);send(0x40,std::vector<uint8_t>(49));assert(output.empty());for(int i=0;i<8;i++){send(0x40,std::vector<uint8_t>(49));assert(output.empty());}send(0x40,std::vector<uint8_t>(49));nak(0x40,5);drain();send(3,{0});ack(3);
 ModeScan scan; assert(scan.tick(65000));assert(modemActiveMode()==1);status(0);
 assert(!scan.tick(65199));assert(scan.tick(65200));assert(modemActiveMode()==2);status(0);
 assert(!scan.tick(65535));assert(scan.tick(64));assert(modemActiveMode()==3);status(0);
 assert(scan.tick(264));assert(modemActiveMode()==4);assert(scan.tick(464));assert(modemActiveMode()==5);assert(scan.tick(664));assert(modemActiveMode()==7);assert(scan.tick(864));assert(modemActiveMode()==1);
 send(3,{5});ack(3);assert(!scan.tick(2000));assert(modemActiveMode()==5);send(3,{0});ack(3);
 assert(scan.tick(2001));send(0x40,std::vector<uint8_t>(49));assert(output.empty());status(5);assert(!scan.tick(2500));drain();send(3,{0});ack(3);
 assert(modemScanSelect(5));output.clear();uint8_t scanSync[48]={0xcd,0xf5,0x90};for(auto b:scanSync)for(int i=7;i>=0;i--)modemRxBit((b>>i)&1);assert(modemDecoded());status(5);assert(!scan.tick(3000));modemRxReset();assert(!modemDecoded());assert(modemHostMode()==0);send(3,{0});ack(3);
 puts("six-mode idle scan, timer rollover, explicit selection, TX preemption, decode lock and overflow recovery PASS");
 send(3,{5});ack(3);output.clear();uint8_t sync[48]={0xcd,0xf5,0x90};for(auto b:sync)for(int i=7;i>=0;i--)modemRxBit((b>>i)&1);assert(output.size()==52&&output[2]==0x40);send(3,{0});nak(3,5);
 puts("parser bounds, recovery, config atomicity, frequency endian, P25/NXDN/M17, backpressure and NXDN RX framing PASS");
 // MMDVMCal: whitelisted description prefix, duplex-style config with the
 // DMR calibration state, CAL_DATA, and return to a normal configuration.
 send(0); assert(output.size()==56&&::memcmp(output.data()+4,"MMDVM_HS-",9)==0);
 assert(::memcmp(output.data()+44," ModeOffsets",12)==0);
 const uint8_t calCfg[24]={0x00,0x00,0x00,0x63,0x80,0x80,0x01,0x00,0x80,0x80,0x80,0x80,
                           0x80,0x80,0x80,0x80,0x00,0x80,0x80,0x00,0x00,0x80,0x86,0x00};
 send(2,std::vector<uint8_t>(calCfg,calCfg+24)); ack(2);          // STATE_DSTARCAL, not simplex
 assert(m_calState==0);
 uint8_t fq[10]={0}; uint32_t cf=438800000; for(int i=0;i<4;i++){fq[1+i]=fq[5+i]=cf>>(i*8);} fq[9]=255;
 send(4,std::vector<uint8_t>(fq,fq+10)); ack(4);
 std::vector<uint8_t> dmr(calCfg,calCfg+24); dmr[3]=98;          // STATE_DMRCAL
 send(2,dmr); ack(2);
 assert(m_calState==98&&modemActiveMode()==2);
 send(1); assert(output.size()==14&&output[4]==2);
 send(0x08); nak(0x08,4);                                        // CAL_DATA needs one byte
 send(0x08,{2}); nak(0x08,4);
 send(0x08,{1}); ack(0x08);                                      // transmitter on
 assert(modemTxPending());
 uint32_t cb=modemBits(); for(int i=0;i<20;i++)modemTick(); assert(modemBits()>cb);
 send(2,dmr); ack(2);                                            // reconfig while calibrating
 send(0x08,{0}); ack(0x08);                                      // transmitter off
 for(int i=0;i<400&&modemTxPending();i++)modemTick();
 assert(!modemTxPending());
 cb=modemBits(); for(int i=0;i<20;i++)modemTick(); assert(modemBits()==cb);
 send(0x08,{1}); ack(0x08);                                      // off path leaves cal usable
 send(0x08,{0}); ack(0x08); for(int i=0;i<400&&modemTxPending();i++)modemTick();
 std::vector<uint8_t> norm(calCfg,calCfg+24); norm[0]=0x80; norm[3]=0;   // back to idle, simplex
 send(2,norm); ack(2);
 assert(m_calState==0&&modemActiveMode()==0);
 send(0x08,{1}); nak(0x08,4);                                    // CAL_DATA outside cal
 puts("MMDVMCal DMR calibration: name, DSTARCAL/DMRCAL config, CAL_DATA on/off/reconfig, exit PASS");
 // MMDVM_SET_OFFSETS (0x0E): per-mode RX/TX offsets in Hz.
 send(0x0E); nak(0x0E,4);                                        // short payload
 std::vector<uint8_t> off(24,0);
 off[12]=0x2C; off[13]=0x01;                                     // P25 slot: RX +300
 off[14]=0x6A; off[15]=0xFF;                                     //           TX -150
 off[4]=0x10; off[5]=0x27;                                       // DMR slot: RX +10000
 send(0x0E,off); ack(0x0E);
 std::vector<uint8_t> p25cfg(norm); p25cfg[1]=0x08; p25cfg[3]=4; // enable P25, select it
 send(2,p25cfg); ack(2);
 assert(modemActiveMode()==4);
 assert(modemRxHz()==438800300U&&modemTxHz()==438799850U);
 assert(modemRxReg()!=0U&&modemTxReg()!=0U);
 send(2,norm); ack(2);                                           // idle: base, no offset
 assert(modemRxHz()==438800000U&&modemTxHz()==438800000U);
 std::vector<uint8_t> dmrcfg(norm); dmrcfg[1]=0x02; dmrcfg[3]=2;
 send(2,dmrcfg); ack(2);
 assert(modemRxHz()==438810000U&&modemTxHz()==438800000U);       // DMR RX +10000 only
 std::vector<uint8_t> bad(off); bad[4]=0x11; bad[5]=0x27;        // DMR RX 10001
 send(0x0E,bad); nak(0x0E,4);                                    // rejected, old kept
 assert(modemRxHz()==438810000U);
 std::vector<uint8_t> extra(off); extra.push_back(0xAA);         // long payload accepted
 send(0x0E,extra); ack(0x0E);
 std::vector<uint8_t> neg(off); neg[4]=0xF0; neg[5]=0xD8;        // DMR RX -10000
 send(0x0E,neg); ack(0x0E);
 uint8_t fq2[10]={0}; uint32_t cf2=420000000; for(int i=0;i<4;i++){fq2[1+i]=fq2[5+i]=cf2>>(i*8);}
 send(4,std::vector<uint8_t>(fq2,fq2+10)); ack(4);               // 419.99 MHz would leave band
 assert(modemRxHz()==420000000U&&modemTxHz()==420000000U);        // falls back to base
 send(4,std::vector<uint8_t>(fq,fq+10)); ack(4);                  // back to 438.8 MHz
 assert(modemRxHz()==438790000U);
 std::vector<uint8_t> zero(24,0); send(0x0E,zero); ack(0x0E);
 assert(modemRxHz()==438800000U&&modemTxHz()==438800000U);
 send(2,norm); ack(2);
 puts("MMDVM_SET_OFFSETS: per-mode RX/TX offsets, validation, band fallback, clear PASS");
 // MMDVMCal DMR BER/sweep retunes while the receiver is decoding: SET_FREQ
 // and same-mode SET_CONFIG are accepted with decoded set; mode changes and
 // SET_MODE stay locked out.
 send(2,dmrcfg); ack(2);
 const uint64_t dmrSync=0x00007F7D5DD57DFDU;
 auto feedSync=[&](){for(int i=47;i>=0;i--)modemRxBit((dmrSync>>i)&1);for(int i=0;i<160;i++)modemRxBit(false);};
 feedSync(); assert(modemDecoded());
 send(4,std::vector<uint8_t>(fq,fq+10)); ack(4);
 assert(!modemDecoded());
 feedSync(); assert(modemDecoded());
 send(2,dmrcfg); ack(2);
 assert(!modemDecoded());
 feedSync(); assert(modemDecoded());
 std::vector<uint8_t> p25x(dmrcfg); p25x[1]=0x08; p25x[3]=4;
 send(2,p25x); nak(2,5);
 send(3,{0}); nak(3,5);
 modemRxReset();
 send(2,norm); ack(2);
 puts("MMDVMCal DMR BER/sweep: retune and same-mode config while decoded PASS");
 // MMDVM_DMR_SHORTLC (0x1C): simplex has no short-LC TX path; ACK and ignore.
 send(0x1C, {0x01,0x02,0x03,0x04,0x05,0x06,0x07,0x08,0x09}); ack(0x1C);
 puts("MMDVM_DMR_SHORTLC ignored with ACK PASS");
 // YSF TX ring is 600 bytes (5 frames + credit); the first queued frame is
 // preloaded into m_poBuffer during the TX preamble (6 frames effective).
 std::vector<uint8_t> ysfcfg(norm); ysfcfg[1]=0x04; ysfcfg[3]=3;
 send(2,ysfcfg); ack(2);
 assert(modemActiveMode()==3);
 send(1); assert(output.size()==14&&output[9]==6);
 std::vector<uint8_t> yf(121,0);
 send(0x20,yf); assert(output.empty());               // first frame queued
 send(1); assert(output[9]==5);                      // ring now has 480 free
 modemTick();                                        // preamble starts, frame preloaded
 send(1); assert(output[9]==6);                      // ring empty again
 for(int i=0;i<5;i++){send(0x20,yf);assert(output.empty());}
 send(0x20,yf); nak(0x20,5);                         // 6 frames total (5 ring + 1 staged)
 drain(); assert(!modemTxPending());
 send(2,norm); ack(2);
 puts("YSF TX queue capacity 600 (5 frames + preload = 6) PASS");
 // MMDVMCal DMR simplex 1031 Hz channel test (STATE_DMRDMO1K).
 std::vector<uint8_t> dmo(calCfg,calCfg+24); dmo[3]=92;
 send(2,dmo); ack(2);
 assert(m_calState==92&&modemActiveMode()==2);
 send(0x08); nak(0x08,4);
 send(0x08,{2}); nak(0x08,4);
 send(0x08,{1}); ack(0x08);
 assert(modemTxPending());
 uint32_t dbits=modemBits();
 for(int i=0;i<400;i++)modemTick();
 assert(modemBits()>dbits);
 send(0x08,{0}); ack(0x08);
 for(int i=0;i<5000&&modemTxPending();i++)modemTick();
 assert(!modemTxPending());
 send(2,norm); ack(2);
 assert(m_calState==0&&modemActiveMode()==0);
 puts("MMDVMCal DMR simplex 1031 Hz (STATE_DMRDMO1K) PASS");
 // MMDVMCal interrupt counter (STATE_INTCAL) with debug frame output gated
 // by the SET_CONFIG debug flag (0x10).
 std::vector<uint8_t> ic(calCfg,calCfg+24); ic[3]=100; ic[0]=0x10;
 send(2,ic); ack(2);
 assert(m_calState==100&&modemActiveMode()==2);
 send(0x08,{1}); ack(0x08);
 send(0x08,{0}); ack(0x08);
 output.clear(); int1Edges=200;
 for(int i=0;i<32000;i++)modemTick();
 assert(int1Edges==0);
 assert(output.size()==25&&output[0]==0xe0&&output[1]==25&&output[2]==0xf3);
 assert(::memcmp(output.data()+3,"Counter INT1/INT2:",18)==0);
 assert(output[21]==0&&output[22]==100&&output[23]==0&&output[24]==0);
 ic[0]=0; send(2,ic); ack(2);                                // debug off
 output.clear(); int1Edges=200;
 for(int i=0;i<32000;i++)modemTick();
 assert(output.empty());
 send(2,norm); ack(2);
 assert(m_calState==0&&modemActiveMode()==0);
 puts("MMDVMCal interrupt counter (STATE_INTCAL) and debug frame PASS");
 // MMDVMCal RSSI mode (STATE_RSSICAL): MMDVM_RSSI_DATA 0x09 frame.
 std::vector<uint8_t> rs(calCfg,calCfg+24); rs[3]=96;
 send(2,rs); ack(2);
 assert(m_calState==96&&modemActiveMode()==2);
 send(0x08,{1}); ack(0x08);
 send(0x08,{0}); ack(0x08);
 output.clear();
 for(int i=0;i<32000;i++)modemTick();
 assert(output.size()==9&&output[0]==0xe0&&output[1]==9&&output[2]==0x09);
 assert(output[3]==0&&output[4]==100&&output[5]==0&&output[6]==100&&output[7]==0&&output[8]==100);
 send(2,norm); ack(2);
 assert(m_calState==0&&modemActiveMode()==0);
 puts("MMDVMCal RSSI mode (STATE_RSSICAL) RSSI_DATA frame PASS");
 // MMDVM_SERIAL_DATA (0x80): Nextion pass-through is absent; ACK and ignore.
 send(0x80, {0x74,0x30,0x2E,0x74,0x78,0x74,0xFF,0xFF,0xFF}); ack(0x80);
 puts("MMDVM_SERIAL_DATA ignored with ACK PASS");
}
int main(){test();}
#else
// AVR compile target intentionally exercises the integrated code via memory only.
// No UART/GPIO/RF writes. The lab executable must not be flashed.
volatile uint8_t labInput,labOutput;
volatile uint32_t labCount;
void modemOutput(uint8_t b){labOutput=b;}
int main(){for(;;){modemFeed(labInput);modemRxBit(labInput&1);modemTick();labCount=modemBits()^modemRxHz()^modemTxHz()^modemRxReg()^modemTxReg();}}
#endif
