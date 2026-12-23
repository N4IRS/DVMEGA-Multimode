AVR_PREFIX ?= avr-
SOURCES = feasibility.cpp DStarRX.cpp DStarTX.cpp DMRDMORX.cpp DMRDMOTX.cpp DMRSlotType.cpp YSFRX.cpp YSFTX.cpp P25RX.cpp P25TX.cpp NXDNRX.cpp NXDNTX.cpp M17RX.cpp M17TX.cpp SerialRB.cpp Utils.cpp
.PHONY: all native clean
all:
	$(AVR_PREFIX)g++ -I. -mmcu=atmega328p -DF_CPU=16000000UL -std=gnu++11 -Os -flto -ffunction-sections -fdata-sections -fno-exceptions -fno-rtti -Wall -Wextra $(SOURCES) -Wl,--gc-sections,-Map=feasibility.map -o feasibility.elf
	$(AVR_PREFIX)size -C --mcu=atmega328p feasibility.elf
native:
	g++ -I. -std=c++11 -O2 -g -fsanitize=address,undefined $(SOURCES) -o native-test
	./native-test
clean:
	rm -f feasibility.elf feasibility.map native-test
INTEGRATION = rf_profile.cpp modem.cpp integration_test.cpp $(filter-out feasibility.cpp,$(SOURCES))
.PHONY: integration integration-native
integration:
	$(AVR_PREFIX)g++ -I. -mmcu=atmega328p -DF_CPU=16000000UL -std=gnu++11 -Os -flto -ffunction-sections -fdata-sections -fno-exceptions -fno-rtti -Wall -Wextra $(INTEGRATION) -Wl,--gc-sections,-Map=integration.map -o integration.elf
	$(AVR_PREFIX)size -C --mcu=atmega328p integration.elf
integration-native:
	g++ -I. -DMULTIMODE_HOST -std=c++11 -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer -no-pie $(INTEGRATION) -o integration-test
	./integration-test
.PHONY: uart-lab
uart-lab:
	$(AVR_PREFIX)g++ -I. -mmcu=atmega328p -DF_CPU=16000000UL -std=gnu++11 -Os -flto -ffunction-sections -fdata-sections -fno-exceptions -fno-rtti -Wall -Wextra uart_lab.cpp $(filter-out integration_test.cpp,$(INTEGRATION)) -Wl,--gc-sections,-Map=uart-lab.map -o uart-lab.elf
	$(AVR_PREFIX)size -C --mcu=atmega328p uart-lab.elf

# UART-only hardware diagnostic. It does not initialize or drive the RF GPIO.
.PHONY: uart-diagnostic
uart-diagnostic:
	$(AVR_PREFIX)g++ -I. -mmcu=atmega328p -DF_CPU=16000000UL -DRX_ONLY_LAB -DUART_ONLY_DIAGNOSTIC -std=gnu++11 -Os -flto -ffunction-sections -fdata-sections -fno-exceptions -fno-rtti -Wall -Wextra $(RX_SOURCES) uart_lab.cpp -Wl,--gc-sections,-Map=$@.map -o $@.elf
	$(AVR_PREFIX)size -C --mcu=atmega328p $@.elf
.PHONY: uart-budget
uart-budget:
	$(AVR_PREFIX)g++ -I. -mmcu=atmega328p -DF_CPU=16000000UL -DRF_BUDGET_ONLY -std=gnu++11 -Os -flto -ffunction-sections -fdata-sections -fno-exceptions -fno-rtti -Wall -Wextra uart_lab.cpp $(filter-out integration_test.cpp,$(INTEGRATION)) -Wl,--gc-sections,-Map=uart-budget.map -o uart-budget.elf
	$(AVR_PREFIX)size -C --mcu=atmega328p uart-budget.elf
RF_LAB = adf_rx_plan.cpp rf_lab_test.cpp $(filter-out integration_test.cpp,$(INTEGRATION))
.PHONY: rf-native rf-budget
rf-native:
	g++ -I. -std=c++11 -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer -no-pie $(RF_LAB) -o rf-native-test
	./rf-native-test
rf-budget:
	$(AVR_PREFIX)g++ -I. -mmcu=atmega328p -DF_CPU=16000000UL -std=gnu++11 -Os -flto -ffunction-sections -fdata-sections -fno-exceptions -fno-rtti -Wall -Wextra $(RF_LAB) -Wl,--gc-sections,-Map=rf-budget.map -o rf-budget.elf
	$(AVR_PREFIX)size -C --mcu=atmega328p rf-budget.elf
.PHONY: uart-rf-budget
uart-rf-budget:
	$(AVR_PREFIX)g++ -I. -mmcu=atmega328p -DF_CPU=16000000UL -DRF_BUDGET_ONLY -DRF_PLAN_BUDGET -std=gnu++11 -Os -flto -ffunction-sections -fdata-sections -fno-exceptions -fno-rtti -Wall -Wextra uart_lab.cpp adf_rx_plan.cpp $(filter-out integration_test.cpp,$(INTEGRATION)) -Wl,--gc-sections,-Map=uart-rf-budget.map -o uart-rf-budget.elf
	$(AVR_PREFIX)size -C --mcu=atmega328p uart-rf-budget.elf
RX_SOURCES = rf_profile.cpp modem.cpp adf_rx_plan.cpp $(filter %RX.cpp,$(SOURCES)) DMRSlotType.cpp Utils.cpp
.PHONY: rx-only-native rx-transport rx-gpio-compile
rx-only-native:
	g++ -I. -DRX_ONLY_LAB -std=c++11 -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer -no-pie $(RX_SOURCES) rx_only_test.cpp -o rx-only-test
	./rx-only-test
rx-transport:
	$(AVR_PREFIX)g++ -I. -mmcu=atmega328p -DF_CPU=16000000UL -DRX_ONLY_LAB -std=gnu++11 -Os -flto -ffunction-sections -fdata-sections -fno-exceptions -fno-rtti -Wall -Wextra $(RX_SOURCES) rx_transport.cpp -Wl,--gc-sections,-Map=rx-transport.map -o rx-transport.elf
	$(AVR_PREFIX)size -C --mcu=atmega328p rx-transport.elf
rx-gpio-compile:
	$(AVR_PREFIX)g++ -I. -mmcu=atmega328p -DF_CPU=16000000UL -DRX_ONLY_LAB -DRX_GPIO_EXPERIMENT -DHOST_WATCHDOG_TRANSPORT -std=gnu++11 -Os -flto -ffunction-sections -fdata-sections -fno-exceptions -fno-rtti -Wall -Wextra $(RX_SOURCES) rx_transport.cpp -Wl,--gc-sections,-Map=rx-gpio-compile.map -o rx-gpio-compile.elf
	$(AVR_PREFIX)size -C --mcu=atmega328p rx-gpio-compile.elf

.PHONY: stock-dmr-rx-compile
stock-dmr-rx-compile:
	$(AVR_PREFIX)g++ -I. -mmcu=atmega328p -DF_CPU=16000000UL -DRX_ONLY_LAB -DRX_GPIO_EXPERIMENT -DHOST_WATCHDOG_TRANSPORT -DSTOCK_DMR_RX_DIAGNOSTIC -std=gnu++11 -Os -flto -ffunction-sections -fdata-sections -fno-exceptions -fno-rtti -Wall -Wextra $(RX_SOURCES) rx_transport.cpp -Wl,--gc-sections,-Map=$@.map -o $@.elf
	$(AVR_PREFIX)size -C --mcu=atmega328p $@.elf

.PHONY: p25-nxdn-m17-rx-compile
p25-nxdn-m17-rx-compile:
	$(AVR_PREFIX)g++ -I. -mmcu=atmega328p -DF_CPU=16000000UL -DRX_ONLY_LAB -DRX_GPIO_EXPERIMENT -DHOST_WATCHDOG_TRANSPORT -DP25_NXDN_M17_RX_DIAGNOSTIC -std=gnu++11 -Os -flto -ffunction-sections -fdata-sections -fno-exceptions -fno-rtti -Wall -Wextra $(RX_SOURCES) rx_transport.cpp -Wl,--gc-sections,-Map=$@.map -o $@.elf
	$(AVR_PREFIX)size -C --mcu=atmega328p $@.elf
.PHONY: tx-clock-avr tx-clock-native
TX_CLOCK_SOURCES = adf_rx_plan.cpp $(filter-out integration_test.cpp,$(INTEGRATION))
tx-clock-avr:
	$(AVR_PREFIX)g++ -I. -mmcu=atmega328p -DF_CPU=16000000UL -DTX_CLOCK_LAB -std=gnu++11 -Os -flto -ffunction-sections -fdata-sections -fno-exceptions -fno-rtti -Wall -Wextra $(TX_CLOCK_SOURCES) tx_transport.cpp -Wl,--gc-sections,-Map=tx-clock-avr.map -o tx-clock-avr.elf
	$(AVR_PREFIX)size -C --mcu=atmega328p tx-clock-avr.elf
tx-clock-native:
	g++ -I. -DTX_CLOCK_LAB -std=c++11 -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer -no-pie $(TX_CLOCK_SOURCES) tx_clock_test.cpp -o tx-clock-test
	./tx-clock-test
.PHONY: external-edge-avr edge-native tx-plan-native
external-edge-avr:
	$(AVR_PREFIX)g++ -I. -mmcu=atmega328p -DF_CPU=16000000UL -DTX_CLOCK_LAB -DHOST_WATCHDOG_TRANSPORT -std=gnu++11 -Os -flto -ffunction-sections -fdata-sections -fno-exceptions -fno-rtti -Wall -Wextra $(TX_CLOCK_SOURCES) rf_tx_plan.cpp external_edge_transport.cpp -Wl,--gc-sections,-Map=external-edge-avr.map -o external-edge-avr.elf
	$(AVR_PREFIX)size -C --mcu=atmega328p external-edge-avr.elf
edge-native:
	g++ -I. -std=c++11 -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer -no-pie rf_edge_test.cpp -o edge-test
	./edge-test
tx-plan-native:
	g++ -I. -std=c++11 -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer -no-pie rf_tx_plan.cpp adf_rx_plan.cpp rf_profile.cpp rf_tx_plan_test.cpp -o tx-plan-test
	./tx-plan-test
.PHONY: edge-integration-native
edge-integration-native:
	g++ -I. -DTX_CLOCK_LAB -std=c++11 -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer -no-pie $(TX_CLOCK_SOURCES) rf_tx_plan.cpp edge_integration_test.cpp -o edge-integration-test
	./edge-integration-test
.PHONY: streaming-native
streaming-native:
	g++ -I. -DTX_CLOCK_LAB -std=c++11 -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer -no-pie $(TX_CLOCK_SOURCES) streaming_test.cpp -o streaming-test
	./streaming-test
.PHONY: uart-ingress-native
uart-ingress-native:
	g++ -I. -std=c++11 -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer -no-pie uart_ingress_test.cpp -o uart-ingress-test
	./uart-ingress-test
.PHONY: p25-fifo-native
p25-fifo-native:
	g++ -I. -DTX_CLOCK_LAB -std=c++11 -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer -no-pie $(TX_CLOCK_SOURCES) p25_fifo_test.cpp -o p25-fifo-test
	./p25-fifo-test
.PHONY: rf-bus-native
rf-bus-native:
	g++ -I. -std=c++11 -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer -no-pie rf_bus_test.cpp rf_tx_plan.cpp adf_rx_plan.cpp rf_profile.cpp -o rf-bus-test
	./rf-bus-test
.PHONY: rx-guard-native
rx-guard-native:
	g++ -I. -std=c++11 -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer -no-pie rx_guard_test.cpp adf_rx_plan.cpp rf_profile.cpp -o rx-guard-test
	./rx-guard-test
.PHONY: host-levels-native
host-levels-native:
	g++ -I. -std=c++11 -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer -no-pie $(filter-out integration_test.cpp,$(INTEGRATION)) adf_rx_plan.cpp rf_tx_plan.cpp host_levels_test.cpp -o host-levels-test
	./host-levels-test

.PHONY: host-watchdog-native
host-watchdog-native:
	g++ -I. -DTX_CLOCK_LAB -DHOST_WATCHDOG_TRANSPORT -std=c++11 -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer -no-pie $(TX_CLOCK_SOURCES) rf_tx_plan.cpp host_watchdog_test.cpp -o host-watchdog-test
	./host-watchdog-test
.PHONY: stock-clock-native
stock-clock-native:
	g++ -I. -std=c++11 -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer -no-pie stock_clock_test.cpp adf_rx_plan.cpp rf_profile.cpp rf_tx_plan.cpp -o stock-clock-test
	./stock-clock-test

.PHONY: rf-shift-native
rf-shift-native:
	g++ -I. -std=c++11 -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer -no-pie rf_shift_test.cpp -o rf-shift-test
	./rf-shift-test

.PHONY: rf-hw-native rf-hw-compile
rf-hw-native:
	g++ -I. -std=c++11 -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer -no-pie rf_hw_sequence_test.cpp adf_rx_plan.cpp rf_profile.cpp rf_tx_plan.cpp -o rf-hw-test
	./rf-hw-test
rf-hw-compile:
	$(AVR_PREFIX)g++ -I. -mmcu=atmega328p -DF_CPU=16000000UL -std=gnu++11 -Os -fstack-usage -ffunction-sections -fdata-sections -fno-exceptions -fno-rtti -Wall -Wextra -c rf_hw_compile.cpp -o rf-hw-compile.o
	$(AVR_PREFIX)size rf-hw-compile.o

# Compile-only targets; never generate an Intel HEX from either.
.PHONY: physical-candidate physical-shadow
physical-candidate physical-shadow:
	$(AVR_PREFIX)g++ -I. -mmcu=atmega328p -DF_CPU=16000000UL -DTX_CLOCK_LAB -DHOST_WATCHDOG_TRANSPORT -DSTOCK_DMR_RF_PROFILE $(if $(filter physical-candidate,$@),-DPHYSICAL_GPIO_COMPILE,) -std=gnu++11 -Os -flto -ffunction-sections -fdata-sections -fno-exceptions -fno-rtti -Wall -Wextra $(TX_CLOCK_SOURCES) rf_tx_plan.cpp physical_candidate.cpp -Wl,--gc-sections,-Map=$@.map -o $@.elf
	$(AVR_PREFIX)size -C --mcu=atmega328p $@.elf

.PHONY: multimode-host
multimode-host:
	$(AVR_PREFIX)g++ -I. -mmcu=atmega328p -DF_CPU=16000000UL -DTX_CLOCK_LAB -DHOST_WATCHDOG_TRANSPORT -DSTOCK_DMR_RF_PROFILE -DPHYSICAL_GPIO_COMPILE -DMULTIMODE_HOST -std=gnu++11 -Os -flto -mrelax -finline-limit=10 -ffunction-sections -fdata-sections -fno-exceptions -fno-rtti -Wall -Wextra $(TX_CLOCK_SOURCES) rf_tx_plan.cpp physical_candidate.cpp -Wl,--gc-sections,-Map=$@.map -o $@.elf
	$(AVR_PREFIX)size -C --mcu=atmega328p $@.elf
	$(AVR_PREFIX)objcopy -O ihex -R .eeprom $@.elf $@.hex

.PHONY: physical-integration-native

# Single-mode tests of the physical TX/RX transport with a one-shot limit.
.PHONY: dmr-tx-bench-compile dmr-voice-bench-compile dmr-live-bench-compile p25-voice-bench-compile p25-live-bench-compile nxdn-live-bench-compile m17-live-bench-compile ysf-live-bench-compile dstar-live-bench-compile multimode-bench-compile
dmr-tx-bench-compile: BENCH_FLAGS = -DTX_BENCH_MODE=2
dmr-voice-bench-compile: BENCH_FLAGS = -DTX_BENCH_MODE=2 -DDMR_VOICE_BENCH
dmr-live-bench-compile: BENCH_FLAGS = -DTX_BENCH_MODE=2 -DDMR_LIVE_BENCH
p25-voice-bench-compile: BENCH_FLAGS = -DTX_BENCH_MODE=4
p25-live-bench-compile: BENCH_FLAGS = -DTX_BENCH_MODE=4 -DP25_LIVE_BENCH
nxdn-live-bench-compile: BENCH_FLAGS = -DTX_BENCH_MODE=5 -DNXDN_LIVE_BENCH
m17-live-bench-compile: BENCH_FLAGS = -DTX_BENCH_MODE=7 -DM17_LIVE_BENCH
ysf-live-bench-compile: BENCH_FLAGS = -DTX_BENCH_MODE=3 -DYSF_LIVE_BENCH
dstar-live-bench-compile: BENCH_FLAGS = -DTX_BENCH_MODE=1 -DDSTAR_LIVE_BENCH
multimode-bench-compile: BENCH_FLAGS = -DTX_BENCH_MODE=0 -DMULTIMODE_BENCH
dmr-tx-bench-compile dmr-voice-bench-compile dmr-live-bench-compile p25-voice-bench-compile p25-live-bench-compile nxdn-live-bench-compile m17-live-bench-compile ysf-live-bench-compile dstar-live-bench-compile multimode-bench-compile:
	$(AVR_PREFIX)g++ -I. -mmcu=atmega328p -DF_CPU=16000000UL -DTX_CLOCK_LAB -DHOST_WATCHDOG_TRANSPORT -DSTOCK_DMR_RF_PROFILE -DPHYSICAL_GPIO_COMPILE $(BENCH_FLAGS) -std=gnu++11 -Os -flto -ffunction-sections -fdata-sections -fno-exceptions -fno-rtti -Wall -Wextra $(TX_CLOCK_SOURCES) rf_tx_plan.cpp physical_candidate.cpp -Wl,--gc-sections,-Map=$@.map -o $@.elf
	$(AVR_PREFIX)size -C --mcu=atmega328p $@.elf

physical-integration-native:
	g++ -I. -DTX_CLOCK_LAB -std=c++11 -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer -no-pie $(TX_CLOCK_SOURCES) rf_tx_plan.cpp physical_integration_test.cpp -o physical-integration-test
	./physical-integration-test
.PHONY: rx-latch-timing-native
rx-latch-timing-native:
	g++ -I. -std=c++11 -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer -no-pie rx_latch_timing_test.cpp -o rx-latch-timing-test
	./rx-latch-timing-test
.PHONY: ms-clock-native
ms-clock-native:
	g++ -I. -std=c++11 -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer -no-pie ms_clock_test.cpp -o ms-clock-test
	./ms-clock-test
