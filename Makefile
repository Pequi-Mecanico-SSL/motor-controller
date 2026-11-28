# Flash: bootloader 0x08000000 (8 KB, write-protected) | firmware 0x08002000 (116 KB)
#        | calibration page 0x0801F000 (2 KB, written by the firmware)
#        | config page 0x0801F800 (2 KB: motor id + termination).
#   make                     build the firmware and the bootloader
#   make firmware-trace [PAUSE=<ms>]   firmware reporting its start-up stages (firmware/build-trace)
#   make install-esc ID=<n> [TERM=1]   SWD: full install of a new/blank board
#   make flash               SWD-write the firmware (lands at 0x08002000, bootloader untouched)
#   make bootloader-flash    SWD: unprotect, write bootloader, protect again
#   make protect / unprotect / protect-info    bootloader write protection
#   make bootsel / boot-info boot from main flash regardless of BOOT0 (PB8)
# Over CAN: tools/canflash.py -m <id> flash firmware/build/firmware.ino.hex

FQBN = STMicroelectronics:stm32:Disco:pnum=B_G431B_ESC1
APP_OFFSET = 0x2000
APP_LIMIT = 126976   # LD_MAX_SIZE: the firmware ends where the calibration page starts
OPENOCD_DIR ?= $(HOME)/.arduino15/packages/STMicroelectronics/tools/xpack-openocd/0.12.0-6
OPENOCD = $(OPENOCD_DIR)/bin/openocd -s $(OPENOCD_DIR)/openocd/scripts \
          -f interface/stlink.cfg -f target/stm32g4x.cfg

all: bootloader firmware

firmware:
	arduino-cli compile -b "$(FQBN)" --build-property build.flash_offset=$(APP_OFFSET) \
	    --build-property upload.maximum_size=$(APP_LIMIT) --output-dir firmware/build firmware

# firmware with the start-up trace (BOOT_TRACE in firmware.ino): stage and reset cause over CAN
firmware-trace:
	arduino-cli compile -b "$(FQBN)" --build-property build.flash_offset=$(APP_OFFSET) \
	    --build-property upload.maximum_size=$(APP_LIMIT) \
	    --build-property "compiler.cpp.extra_flags=-DBOOT_TRACE=$(or $(PAUSE),50)" \
	    --output-dir firmware/build-trace firmware

flash: firmware
	st-flash --reset --format ihex write firmware/build/firmware.ino.hex

bootloader:
	$(MAKE) -C bootloader

bootloader-flash: bootloader unprotect
	st-flash write bootloader/build/canboot.bin 0x8000000
	$(MAKE) protect

# set-opt <reg offset>,<value>,<mask>,<info target>,<readback pattern>,<message>
# The option load resets the MCU under the debugger and now and then neither
# reports success nor takes effect: retry until the readback agrees.
set-opt = for try in 1 2 3; do \
	  $(OPENOCD) -c "init; reset halt; stm32l4x option_write 0 $(1) $(2) $(3); stm32l4x option_load 0; exit" >/dev/null 2>&1; \
	  st-flash reset >/dev/null 2>&1; \
	  if $(MAKE) -s $(4) | grep -q "$(5)"; then echo "$(6)"; exit 0; fi; \
	  echo "option bytes not applied, retrying ($$try)"; \
	done; echo "FAILED: $(6)"; exit 1

# write protection of pages 0-3 (WRP1A start/end page; start > end = off,
# factory 0x7f/0x40)
protect:
	@$(call set-opt,0x2c,0x00030000,0x007f007f,protect-info,protected areas: .0.3.,bootloader write-protected)

unprotect:
	@$(call set-opt,0x2c,0x0040007f,0x007f007f,protect-info,no protected areas,write protection off)

protect-info:
	$(OPENOCD) -c init -c "flash probe 0" -c "stm32l4x option_read 0 0x2c" -c "stm32l4x wrp_info 0" -c exit 2>&1 | grep -E "Option|protected"

# Boot from main flash regardless of the BOOT0 pin (OPTR nSWBOOT0=0, nBOOT0=1).
# BOOT0 is PB8, a hall input pad with a pull-up, so pin boot would pick the
# ROM bootloader.
bootsel:
	@$(call set-opt,0x20,0x08000000,0x0c000000,boot-info,boot: main flash,boot source fixed to main flash)

boot-info:
	@$(OPENOCD) -c init -c "stm32l4x option_read 0 0x20" -c exit 2>&1 | sed -n 's/.*<0x40022020> = 0x\([0-9a-f]*\).*/\1/p' | \
	  { read v; [ $$(( 0x$$v >> 26 & 3 )) = 2 ] && echo "boot: main flash" || echo "boot: BOOT0 pin or system memory (OPTR 0x$$v)"; }

pc:
	@$(OPENOCD) -c init -c halt -c "reg pc" -c resume -c exit 2>&1 | sed -n 's/^pc (\/32): //p'

install-esc: bootloader firmware
	@test -n "$(ID)" || { echo "usage: make install-esc ID=<0-62> [TERM=1]"; exit 1; }
	python3 tools/canflash.py cfgbin $(ID) $(if $(filter 1,$(TERM)),--term) -o bootloader/build/config.bin
	$(MAKE) unprotect
	st-flash write bootloader/build/canboot.bin 0x8000000
	st-flash --format ihex write firmware/build/firmware.ino.hex
	st-flash write bootloader/build/config.bin 0x801F800
	$(MAKE) bootsel
	$(MAKE) protect

.PHONY: all firmware firmware-trace flash bootloader bootloader-flash protect unprotect protect-info bootsel boot-info pc install-esc
