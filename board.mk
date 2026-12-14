ifneq ($(findstring EFI_BOOTLOADER,$(DDEFS)),)
  # Bootloader build: skip app-only board configuration
  BOARDCPPSRC =
else
  BOARDCPPSRC = $(BOARD_DIR)/board_configuration.cpp \
                $(BOARD_DIR)/board_config.cpp \
                $(BOARD_DIR)/board_can.cpp \
                $(BOARD_DIR)/board_etb_control.cpp \
                $(BOARD_DIR)/board_etb_maps.cpp \
                $(BOARD_DIR)/board_instant_accel_shot.cpp \
                $(BOARD_DIR)/board_uds.cpp \
                $(BOARD_DIR)/board_autotune.cpp \
                $(BOARD_DIR)/board_atIdleBase.cpp \
                $(BOARD_DIR)/board_learn_run.cpp \
                $(BOARD_DIR)/board_page3.cpp
endif

BOARDINC += $(BOARD_DIR)/generated/controllers/generated
# rusEFI only includes its own console/binary/generated; without this, live_data.cpp compiles the core
# live_data_fragments.h (no board live data) while TS_TOTAL_OUTPUT_SIZE includes it, breaking output channel reads
BOARDINC += $(BOARD_DIR)/generated/console/binary/generated

# defines SHORT_BOARD_NAME
include $(BOARD_DIR)/meta-info.env

# this includes knock and mux control settings
include $(BOARDS_DIR)/hellen/hellen-common-mega144.mk

# We dont need this kind of board detection? 0xF000 + 99 = 61539
DDEFS += -DHW_HELLEN_SKIP_BOARD_TYPE=TRUE
DDEFS += -DSTATIC_BOARD_ID=61539

# Just making sure
DDEFS += -DADC_MUX_PIN=Gpio::F2

# ACR Management
DDEFS += -DEFI_HD_ACR=TRUE
DDEFS += -DEFI_HD_ADVANCED_ACR=TRUE
DDEFS += -DEFI_HD_ADVANCED_ACR_DEBUG=FALSE

# We want to use ADC3 for knock sampling
DDEFS += -DSTM32_ADC_USE_ADC3=TRUE
DDEFS += -DEFI_SOFTWARE_KNOCK=TRUE

# We want bluetooth and have maybe twisted rx/tx vs hellen default?
# Is there actually a problem with UART on F7?
DDEFS += -DEFI_CONSOLE_TX_BRAIN_PIN=Gpio::D5 -DEFI_CONSOLE_RX_BRAIN_PIN=Gpio::D6
DDEFS += -DTS_PRIMARY_UxART_PORT=SD2 -DEFI_TS_PRIMARY_IS_SERIAL=TRUE -DSTM32_SERIAL_USE_USART2=TRUE -DSTM32_UART_USE_USART2=FALSE

# Our custom code that only relates to our "special use cases"
DDEFS += -DEFI_HD_DP=TRUE

# Store LTFT in internal flash (not SD storage backend)
DDEFS += -DEFI_STORAGE_SD=FALSE

# USB manufacturer and product strings shown by host OS
# Manufacturer: Don Performance GmbH
DDEFS += -DUSB_MANUFACTURER_STRING_CONTENT="'D', 0, 'o', 0, 'n', 0, ' ', 0, 'P', 0, 'e', 0, 'r', 0, 'f', 0, 'o', 0, 'r', 0, 'm', 0, 'a', 0, 'n', 0, 'c', 0, 'e', 0, ' ', 0, 'G', 0, 'm', 0, 'b', 0, 'H', 0"
DDEFS += -DUSB_DESCRIPTOR_STRING_CONTENT="'B', 0, 'r', 0, 'e', 0, 'm', 0, 'e', 0, 'r', 0, 'E', 0, 'C', 0, 'U', 0"

# OpenBLT CAN IDs (standard 11-bit)
DDEFS += -DBOOT_COM_CAN_RX_MSG_ID=0x7E0 -DBOOT_COM_CAN_TX_MSG_ID=0x7E8 -DBOOT_COM_CAN_EXT=0
# OpenBLT CAN physical pins: match main firmware CAN1 (PD0/PD1)
DDEFS += -DBOOT_COM_CAN_CHANNEL_INDEX=0
DDEFS += -DOPENBLT_CAN_RX_PORT=GPIOD -DOPENBLT_CAN_RX_PIN=0
DDEFS += -DOPENBLT_CAN_TX_PORT=GPIOD -DOPENBLT_CAN_TX_PIN=1
# Keep CAN1 TX recessive while bootloader/main firmware are still before CAN init.
DDEFS += -DEFI_GPIOD1_DEFAULT_PULLUP=1 -DEFI_CAN_TX_RECESSIVE_PULLUP=1

# Keep TunerStudio-over-CAN ISO-TP frames padded to classic CAN DLC 8.
DDEFS += -DTSCAN_ALWAYS_DLC_8=TRUE

# This custom firmware does not use Lua scripting or WiFi.
DDEFS += -DEFI_LUA=FALSE
DDEFS += -DEFI_LUA_LOOKUP=FALSE
DDEFS += -DWITH_LUA_CONSUMPTION=FALSE
DDEFS += -DWITH_LUA_PID=FALSE
DDEFS += -DWITH_LUA_STOP_ENGINE=FALSE
DDEFS += -DEFI_WIFI=FALSE
DDEFS += -DEFI_TCU=FALSE
