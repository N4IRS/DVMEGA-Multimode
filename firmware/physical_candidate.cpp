// Physical integration shared by the compile-only, bench, and WPSD builds.
#if defined(MULTIMODE_HOST) && (!defined(PHYSICAL_GPIO_COMPILE) || !defined(HOST_WATCHDOG_TRANSPORT) || defined(TX_BENCH_MODE))
#error The WPSD image requires physical RF I/O and the host watchdog, without bench controls.
#endif
#include "modem.h"
#include "ms_clock.h"
#include "adf_rx_plan.h"
#include "rf_bit_queue.h"
#include "scan.h"
#include "tx_service.h"
#include "rf_edge.h"
#include "rf_edge_dispatch.h"
#include "rx_latch_timing.h"
#include "rf_tx_plan.h"
#include "edge_watchdog.h"
#include "host_watchdog.h"
#include "uart_ingress.h"
#include "rf_hw_sequence.h"
#include "uhf_pins.h"
#include "rx_guard.h"
#include <avr/interrupt.h>
#include <util/atomic.h>
#include <util/delay.h>
#ifdef RX_GPIO_EXPERIMENT
#error TX bench must never enable RF GPIO
#endif
static TxService txService;
static RfEdge rfEdge;
static volatile uint8_t edgeCount;
// No RF activity is possible in the default lab build. The separate
// GPIO candidate is linked only for code-size and disassembly analysis.
struct CandidatePins {
#ifdef PHYSICAL_GPIO_COMPILE
 static void data(bool v){if(v)PORTB|=_BV(PB2);else PORTB&=uint8_t(~_BV(PB2));}
 static void clock(bool v){if(v)PORTD|=_BV(PD7);else PORTD&=uint8_t(~_BV(PD7));}
 static void latch(bool v){if(v)PORTB|=_BV(PB3);else PORTB&=uint8_t(~_BV(PB3));}
 static inline __attribute__((always_inline)) void tx(bool v){if(v)PORTB|=_BV(PB1);else PORTB&=uint8_t(~_BV(PB1));}
 static void init(){PORTD&=uint8_t(~_BV(PD7));PORTB&=uint8_t(~(_BV(PB1)|_BV(PB2)|_BV(PB3)));DDRD|=_BV(PD7);DDRB|=_BV(PB1)|_BV(PB2)|_BV(PB3);}
#else
 static volatile uint8_t shadow;
 static void set(uint8_t m,bool v){if(v)shadow|=m;else shadow&=uint8_t(~m);}
 static void data(bool v){set(1,v);} static void clock(bool v){set(2,v);} static void latch(bool v){set(4,v);} static inline __attribute__((always_inline)) void tx(bool v){set(8,v);} static void init(){shadow=0;}
#endif
 static void delay(){_delay_us(1);}
 static uint8_t edgeTime;
 static bool txDeadline(){return RxLatchTiming::txOnTime(edgeTime,TCNT0);}
 static bool rxDelay(){
  RxLatchTiming::Result r;
  do {r=RxLatchTiming::classify(edgeTime,TCNT0);} while(r==RxLatchTiming::WAIT);
  return r==RxLatchTiming::READY;
 }
};
uint8_t CandidatePins::edgeTime;
#ifndef PHYSICAL_GPIO_COMPILE
volatile uint8_t CandidatePins::shadow;
#endif
static RfHardwareSequence<CandidatePins> bus;
static volatile bool fourFsk;
static volatile bool shutdownPending;
static void failISR(){rfEdge.fault(txService.clock);bus.requestFault();shutdownPending=true;EIMSK&=uint8_t(~RF_CLOCK_MASK);CandidatePins::tx(false);}

static EdgeWatchdog watchdog;
static HostWatchdog host;
static bool rxWordStaged;
#ifdef TX_BENCH_MODE
static uint8_t benchFramesUsed;
static bool benchRFArmed;
#if defined(DMR_LIVE_BENCH) || defined(P25_LIVE_BENCH) || defined(NXDN_LIVE_BENCH) || defined(M17_LIVE_BENCH) || defined(YSF_LIVE_BENCH) || defined(DSTAR_LIVE_BENCH)
static bool benchPermitted=true;
#else
static bool benchPermitted;
#endif
static uint16_t benchStarted;
#ifdef MULTIMODE_BENCH
static uint16_t benchGeneration, benchArmTime;
static constexpr uint16_t BENCH_ARM_TIMEOUT_MS=1500;
static constexpr uint16_t BENCH_LIMIT_MS=3100;
static constexpr uint8_t BENCH_FRAME_LIMIT=122;
#elif TX_BENCH_MODE==4
static constexpr uint16_t BENCH_LIMIT_MS=2500;
static constexpr uint8_t BENCH_FRAME_LIMIT=12;
#elif defined(DSTAR_LIVE_BENCH)
static constexpr uint16_t BENCH_LIMIT_MS=3100;
static constexpr uint8_t BENCH_FRAME_LIMIT=122;
#elif defined(YSF_LIVE_BENCH)
static constexpr uint16_t BENCH_LIMIT_MS=3100;
static constexpr uint8_t BENCH_FRAME_LIMIT=22;
#elif defined(M17_LIVE_BENCH)
static constexpr uint16_t BENCH_LIMIT_MS=3100;
static constexpr uint8_t BENCH_FRAME_LIMIT=58;
#elif defined(NXDN_LIVE_BENCH)
static constexpr uint16_t BENCH_LIMIT_MS=3100;
static constexpr uint8_t BENCH_FRAME_LIMIT=32;
#elif defined(DMR_LIVE_BENCH)
static constexpr uint16_t BENCH_LIMIT_MS=3100;
static constexpr uint8_t BENCH_FRAME_LIMIT=40;
#elif defined(DMR_VOICE_BENCH)
static constexpr uint16_t BENCH_LIMIT_MS=2500;
static constexpr uint8_t BENCH_FRAME_LIMIT=28;
#else
static constexpr uint16_t BENCH_LIMIT_MS=1000;
static constexpr uint8_t BENCH_FRAME_LIMIT=1;
#endif
void transportCountBenchFrame(){++benchFramesUsed;}
#endif
uint16_t transportSpace(){return txService.space();}
void transportWrite(bool b){txService.write(b);}
bool transportBusy(){return txService.clock.busy();}
bool transportAccepting(){
#ifdef TX_BENCH_MODE
 if(!benchPermitted||benchFramesUsed>=BENCH_FRAME_LIMIT)return false;
#ifdef MULTIMODE_BENCH
 if(benchGeneration!=modemRFGeneration())return false;
#endif
#endif
 return !shutdownPending&&host.ready()&&txService.accepting();
}
bool transportClaimData(){bool ok;ATOMIC_BLOCK(ATOMIC_RESTORESTATE){ok=!shutdownPending&&host.ready()&&txService.claimData();}return ok;}
bool transportReleaseData(){bool ok;ATOMIC_BLOCK(ATOMIC_RESTORESTATE){ok=txService.releaseData();}return ok;}
#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/atomic.h>
#include <util/delay.h>
#include <util/delay.h>
static UartIngress uart;
static RxBitQueue bits;
static ModeScan scanner;
static uint16_t seenGeneration, settleSince;
static bool settling, receiving;
static uint8_t planIndex;
static uint32_t plan[RX_PLAN_WORDS];
// Inputs the current plan was built for. A calibration TX reconfigure may
// move them while a burst is running; COMPLETE then must not swallow the
// generation bump that requests the retune.
static uint8_t planMode=0xFF;
static uint32_t planHz;
static bool planLow;
static bool planCurrent(){return modemActiveMode()==planMode&&modemRxHz()==planHz&&modemLowYSF()==planLow;}
static uint16_t hostNow;
#ifdef TX_BENCH_MODE
bool transportArmBenchTX(){
#ifdef MULTIMODE_BENCH
 // Arm only an explicit, settled receive mode. A retune or host loss
 // invalidates the arm, and every burst must be armed separately.
 if(benchPermitted||shutdownPending||!host.ready()||!receiving||!modemHostMode()||
    seenGeneration!=modemRFGeneration()||modemDecoded()||modemTxPending()||
    transportBusy())return false;
 benchFramesUsed=0;
 benchGeneration=seenGeneration;
 benchArmTime=hostNow;
#else
 if(benchFramesUsed||shutdownPending||!host.ready()||!receiving||modemActiveMode()!=TX_BENCH_MODE)return false;
#endif
 benchPermitted=true;
 return true;
}
#endif

ISR(USART_RX_vect){uint8_t f=UCSR0A,b=UDR0;if(uart.push(b,f&(_BV(FE0)|_BV(DOR0)|_BV(UPE0)))){failISR();}}
ISR(RF_CLOCK_IRQ){
 CandidatePins::edgeTime=TCNT0;
 bool bit=false;uint8_t ev=rfEdge.edge(rfClockLevel(),rfDataLevel(),txService.clock,bit);
 if(!ev)return;
 ++edgeCount;
 ++int1Edges;
 if(!dispatchRfTransition<CandidatePins>(bus,ev,bit,fourFsk,modemInvertTX())){failISR();return;}
 if(ev&RfEdge::RX_BIT){if(!txService.clock.busy())bits.push(bit);}

}
void transportStatusPoll(){host.renew(hostNow);}
void modemOutput(uint8_t b){while(!(UCSR0A&_BV(UDRE0))){if(shutdownPending)return;}if(!shutdownPending)UDR0=b;}
static void stopRX(){ATOMIC_BLOCK(ATOMIC_RESTORESTATE){EIMSK&=uint8_t(~RF_CLOCK_MASK);bits.reset();rfEdge.reset(rfClockLevel());receiving=false;settling=false;}}
static void serviceShutdown(){
#ifdef TX_BENCH_MODE
 benchRFArmed=false;
 benchPermitted=false;
#endif
 stopRX();bus.requestFault();CandidatePins::tx(false);bus.shutdown();
 ATOMIC_BLOCK(ATOMIC_RESTORESTATE){shutdownPending=false;}
}
static void hostLost(){serviceShutdown();ATOMIC_BLOCK(ATOMIC_RESTORESTATE){txService.clock.reset();}modemHostLost();}
static RfShift<CandidatePins> initShift;
static bool writeWord(uint32_t word){
 if(uart.quarantined()||shutdownPending)return false;
 initShift.stage(word);
 bool ok=false;ATOMIC_BLOCK(ATOMIC_RESTORESTATE){if(!uart.quarantined()&&!shutdownPending)ok=initShift.latch();}
 return ok;
}
static void retune(uint16_t now){stopRX();planMode=0xFF;if(uart.quarantined()||shutdownPending)return;bus.requestFault();seenGeneration=modemRFGeneration();if(!modemRxReady()||!adfRxPlan(modemActiveMode(),modemRxHz(),modemLowYSF(),plan))return;
 // R0/R1 use stock SPI routing and PLL; candidate mode profiles remain unvalidated.
 if(!guardedRxPlanFor(modemActiveMode(),modemRxHz(),modemLowYSF(),plan))return;
 planMode=modemActiveMode();planHz=modemRxHz();planLow=modemLowYSF();
 if(!writeWord(PA_OFF_WORD))return;
 for(planIndex=0;planIndex<5;planIndex++)if(!writeWord(plan[planIndex]))return;
 settling=true;settleSince=now;
}
static void startRX(){
 ATOMIC_BLOCK(ATOMIC_RESTORESTATE){
  if(uart.quarantined()||shutdownPending){failISR();return;}
  EIFR=RF_CLOCK_FLAG;
  rfEdge.reset(rfClockLevel());
  EIMSK|=RF_CLOCK_MASK;
  receiving=true;
 }
}
static void advanceRF(uint16_t now){if(seenGeneration!=modemRFGeneration())retune(now);if(settling&&uint16_t(now-settleSince)>=50){for(;planIndex<RX_PLAN_WORDS;planIndex++)if(!writeWord(plan[planIndex])){settling=false;return;}settling=false;
 if(uart.quarantined()||shutdownPending||!bus.beginRX(plan[5],plan[6],[](){return !uart.quarantined()&&!shutdownPending;}))return;
 startRX();}}
int main(){
 // HR3.26 UHF: D3 clock, D8 receive data, D9 TX candidate output.
 EIMSK=0;rfInputs();CandidatePins::init();bus.shutdown();

 EICRA=RF_CLOCK_CHANGE;EIFR=RF_CLOCK_FLAG;
 UCSR0A=_BV(U2X0);UBRR0H=0;UBRR0L=16;UCSR0C=_BV(UCSZ01)|_BV(UCSZ00);UCSR0B=_BV(RXEN0)|_BV(TXEN0)|_BV(RXCIE0);
 TCCR0A=0;TCCR0B=_BV(CS01);TCNT0=0;TIMSK0=0;
 TCCR1A=0;TCCR1B=_BV(CS11)|_BV(CS10);MillisecondClock elapsed(TCNT1);uint16_t packetLast=0;bool packetActive=false;sei();
 for(;;){uint16_t ms=elapsed.poll(TCNT1);
   hostNow=ms;if(host.tick(ms)){hostLost();packetActive=false;}
#ifdef MULTIMODE_BENCH
   if(benchPermitted&&!benchRFArmed&&
      (benchGeneration!=modemRFGeneration()||
       (!benchFramesUsed&&uint16_t(ms-benchArmTime)>=BENCH_ARM_TIMEOUT_MS)))benchPermitted=false;
#endif
#ifdef TX_BENCH_MODE
   if(benchRFArmed&&uint16_t(ms-benchStarted)>=BENCH_LIMIT_MS){
     ATOMIC_BLOCK(ATOMIC_RESTORESTATE){failISR();}
   }
#endif
   uint8_t b=0;UartIngress::Result ur;ATOMIC_BLOCK(ATOMIC_RESTORESTATE){ur=uart.poll(ms,b);}
   if(ur==UartIngress::FAULT){host.invalidate();hostLost();packetActive=false;continue;}
   if(ur==UartIngress::BLOCKED)continue;
   if(ur==UartIngress::RECOVERED){retune(ms);continue;}
   if(ur==UartIngress::BYTE){modemFeed(b);packetLast=ms;packetActive=true;}else if(packetActive&&uint16_t(ms-packetLast)>=200){modemResetParser();packetActive=false;}
   if(uart.quarantined())continue;
   if(shutdownPending){serviceShutdown();txService.before();advanceRF(ms);continue;}
   // Retune and finish settling before starting the external-edge experiment.
   advanceRF(ms);if(!settling&&scanner.tick(ms))advanceRF(ms);
   if(receiving){
     uint8_t phase=txService.clock.phase();
     if(phase==TxClock::FAULT||phase==TxClock::COMPLETE){
       stopRX();
       if(phase==TxClock::COMPLETE&&bus.finishRX()){
#ifdef TX_BENCH_MODE
         benchRFArmed=false;
         benchPermitted=false;
#endif
         // R0 was latched by the RF ISR, and finishRX restored RX R2.
         // Reconfiguring RF during TX is only possible in a calibration
         // session. Acknowledge the generation increment from resetting the
         // mode's frame state only when the plan inputs did not move; if they
         // did (frequency change during calibration), let advanceRF retune.
         txService.before();
         if(planCurrent())seenGeneration=modemRFGeneration();
         startRX();
       }else{
         serviceShutdown();
         txService.before();
         advanceRF(ms);
       }
     }else{
       modemTick();
       bool prepareTX;
       ATOMIC_BLOCK(ATOMIC_RESTORESTATE){
         txService.after();
         // The RX latch ISR updates both phases. Read them together so a
         // completed burst cannot look like a new burst awaiting TX.
         prepareTX=txService.clock.phase()==TxClock::RUNNING&&rfEdge.phase()==RfEdge::RX;
       }
       if(prepareTX){
#ifdef TX_BENCH_MODE
         benchStarted=ms;
         benchRFArmed=true;
#endif
         uint32_t r2;
         uint8_t power=modemRFPower();
#ifdef DMR_LIVE_BENCH
         if(power>32)power=32;
#endif
         if(adfTxHostR2(plan[6],modemTxLevel(),power,r2)){
           // Shift with interrupts enabled. Publish both state machines atomically.
           // SET_FREQ already validated and calculated the transmit PLL word.
           bool prepared=bus.prepareTX(modemTxReg(),r2);
           ATOMIC_BLOCK(ATOMIC_RESTORESTATE){bits.reset();rxWordStaged=false;fourFsk=modemActiveMode()!=1;if(prepared&&!uart.quarantined()&&bus.armTX()&&rfEdge.arm(txService.clock,fourFsk,rfClockLevel()))watchdog.arm(ms,edgeCount);else{failISR();}}
         }else{ATOMIC_BLOCK(ATOMIC_RESTORESTATE){failISR();}}
       }
       if(!rxWordStaged&&rfEdge.phase()==RfEdge::TX){
         bool prepared=bus.prepareRX();
         ATOMIC_BLOCK(ATOMIC_RESTORESTATE){rxWordStaged=prepared&&bus.armRX()&&rfEdge.stageRX();if(!rxWordStaged)failISR();}
       }
       ATOMIC_BLOCK(ATOMIC_RESTORESTATE){
         if(rfEdge.phase()!=RfEdge::RX&&rfEdge.phase()!=RfEdge::FAILED){
           if(watchdog.expired(ms,edgeCount)){failISR();}
         }
       }
     }
   }
   if(receiving&&!transportBusy()){if(bits.failed()){stopRX();modemRxReset();advanceRF(ms);}else{bool invert=modemInvertRX();
#ifdef STOCK_DMR_RF_PROFILE
     if(modemActiveMode()==2)invert=!invert;
     if(modemActiveMode()==3&&!modemLowYSF())invert=!invert;
#endif
     bool bit;
     for(uint8_t i=0;i<16&&bits.pop(bit);i++)modemRxBit(bit^invert);}}
 }
}
