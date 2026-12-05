# SPDX-License-Identifier: GPL-2.0-or-later
# Copyright (C) 2026 Adam Polkosnik
# Build gmacprobe and gmac.device for AmigaOS 4 (PowerPC).
#
# Cross-compiling (adtools ppc-amigaos-gcc):
#   make SDK=/path/to/SDK/include/include_h
# On AmigaOS 4 itself:
#   make CC=gcc
#
# gmac_off.kmod is a kernel module (linked at 0 like the CD's kmods).
# The programs are built without the C library (-nostdlib), so they do not
# depend on the newlib version of the machine they run on.

CC      ?= ppc-amigaos-gcc
SDK     ?=
INCS    := -Iinclude $(if $(SDK),-I$(SDK))
CFLAGS  := -O2 -Wall -std=gnu99 -ffreestanding -fno-builtin \
           -fno-tree-loop-distribute-patterns -Wno-deprecated-declarations \
           $(INCS)
LDFLAGS := -nostartfiles -nostdlib
LIBS    := -lgcc

all: gmacprobe gmac.device gmac_off.kmod

gmacprobe: src/gmacprobe.c include/oftree.h include/gmac_hw.h
	$(CC) $(CFLAGS) $(LDFLAGS) -o $@ src/gmacprobe.c $(LIBS)

gmac.device: src/gmac_device.c include/oftree.h include/gmac_hw.h
	$(CC) $(CFLAGS) $(LDFLAGS) -o $@ src/gmac_device.c $(LIBS)

gmac_off.kmod: src/gmac_off.c
	$(CC) $(CFLAGS) -fno-asynchronous-unwind-tables $(LDFLAGS) -Wl,-n,-Ttext=0,-Tdata=0x100 -o $@ src/gmac_off.c

clean:
	rm -f gmacprobe gmac.device gmac_off.kmod

.PHONY: all clean
