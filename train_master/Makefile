#
#  Generic and Simple GNU ARM Makefile 
#
#  Designed for the gnu-arm-none-eabi tool chain
#
#       Features
#               - create hex file
#               - create assembler listing (.dis)
#
#       Limitations
#               - only C-files supported
#               - no automatic dependency checking (call "make clean" if any .h files are changed)
#
#       Targets:
#               make
#                       create hex file, no upload
#               make upload
#                       create and upload hex file
#               make clean
#                       delete all generated files
#
#================================================
# External tools

GCCBINPATH:=/usr/bin/

#================================================
# Project Information

# The name for the project
TARGETNAME:=train_master

# The source files of the project
CSRC:=$(wildcard *.c) 
SSRC:=$(wildcard ../sys/*.s)

# The CPU architecture (will be used for -mcpu)
MCPU:=cortex-m0plus

# Include directory for the system include files
SYSINC:=../sys
SYSSRC:=$(wildcard ../sys/*.c)

# Include directory for the u8g2 include files
U8G2INC:=../../u8g2/csrc/
U8G2SRC:=$(wildcard ../../u8g2/csrc/*.c)

# Include directory for other common files
COMMONINC:=../common
COMMONSRC:=$(wildcard ../common/*.c)

# Directory for the linker script
LDSCRIPTDIR:=../sys
LDSCRIPT:=stm32g031x8.ld

#================================================
# Main part of the Makefile starts here. Usually no changes are needed.

# Internal Variable Names
LIBNAME:=$(TARGETNAME).a
ELFNAME:=$(TARGETNAME).elf
HEXNAME:=$(TARGETNAME).hex
DISNAME:=$(TARGETNAME).dis
MAPNAME:=$(TARGETNAME).map
OBJ:=$(CSRC:.c=.o) $(SSRC:.s=.o) $(SYSSRC:.c=.o) $(U8G2SRC:.c=.o) $(COMMONSRC:.c=.o)

# Replace standard build tools by arm tools
AS:=$(GCCBINPATH)arm-none-eabi-as
CC:=$(GCCBINPATH)arm-none-eabi-gcc
AR:=$(GCCBINPATH)arm-none-eabi-ar
OBJCOPY:=$(GCCBINPATH)arm-none-eabi-objcopy
OBJDUMP:=$(GCCBINPATH)arm-none-eabi-objdump
SIZE:=$(GCCBINPATH)arm-none-eabi-size

# Common flags
COMMON_FLAGS = -mthumb -mcpu=$(MCPU)
COMMON_FLAGS += -DSTM32G031xx
COMMON_FLAGS += -Wall -I. -I$(SYSINC) -I$(U8G2INC) -I$(COMMONINC) 
COMMON_FLAGS += -Os 
COMMON_FLAGS += -ffunction-sections -fdata-sections -DUSER_VECT_TAB_ADDRESS
# C flags
CFLAGS:=$(COMMON_FLAGS) -std=gnu99 
# LD flags
GC:=-Wl,--gc-sections -Wl,--undefined=__isr_vector
MAP:=-Wl,-Map=$(MAPNAME)
LFLAGS:=$(COMMON_FLAGS) $(GC) $(MAP)
LDLIBS:=--specs=nano.specs -L$(LDSCRIPTDIR) -T $(LDSCRIPT)
ARFLAGS=rvU

# Additional Suffixes
.SUFFIXES: .elf .hex .bin .dis
.SECONDARY:

# Targets
.PHONY: all
all: $(DISNAME) $(HEXNAME)
	$(SIZE) $(ELFNAME)

.PHONY: upload
upload: $(DISNAME) $(HEXNAME) $(ELFNAME)
	/home/kraus/git/stm32flash-code/stm32flash -b 230400 -e 127 -g 0 -w $(HEXNAME) -v /dev/ttyUSB0
	$(SIZE) $(ELFNAME)

.PHONY: flash
flash: $(DISNAME) $(HEXNAME) $(ELFNAME)
	st-flash --freq 500 --format ihex write $(HEXNAME)

.PHONY: clean
clean:
	$(RM) $(OBJ) $(HEXNAME) $(ELFNAME) $(LIBNAME) $(DISNAME) $(MAPNAME) libssp.a libssp_nonshared.a

# implicit rules
.elf.hex:
	$(OBJCOPY) -O ihex $< $@

# explicit rules
$(ELFNAME): $(LIBNAME)($(OBJ)) libssp.a libssp_nonshared.a
	$(LINK.o) $(LFLAGS) $(LIBNAME) $(LDLIBS) -o $@

$(DISNAME): $(ELFNAME)
	$(OBJDUMP) -D -S $< > $@

# create empty ssp libs for -fstack-protector
libssp.a:
	$(AR) rcs $@

libssp_nonshared.a:
	$(AR) rcs $@
