/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright (C) 2026 Adam Polkosnik */
/*
 * gmac_off.kmod - "start without network" marker for the Mac Mini CD.
 *
 * Listed as a MODULE in the "_no_network" Kicklayout configurations. It
 * contains only a Resident tag named "gmac.off" and no code that runs:
 * its flags ask for no initialisation, so the kernel just lists it.
 * gmac.device calls FindResident("gmac.off") before touching the hardware
 * and does not start when it is there. That gives a way to boot the
 * read-only CD without the built-in Ethernet driver, should it ever hang.
 */
#include <exec/types.h>
#include <exec/resident.h>
#include <exec/nodes.h>

int32 _start(void)
{
    return -1;
}

/* Everything in .text, so the module is one small segment like the CD's
   kmods (the amigaos linker script page-aligns .rodata). */
#define IN_TEXT __attribute__((used, section(".text.gmacoff")))

static const char tag_name[] IN_TEXT = "gmac.off";
static const char tag_id[] IN_TEXT = "gmac.off 1.0 (4.12.2026) - boot without gmac.device\r\n";

const struct Resident IN_TEXT gmac_off_tag =
{
    RTC_MATCHWORD,
    (struct Resident *)&gmac_off_tag,
    (APTR)(&gmac_off_tag + 1),
    RTF_NATIVE,                 /* no RTF_COLDSTART/RTF_AFTERDOS: never initialised */
    1,
    NT_UNKNOWN,
    -128,
    (STRPTR)tag_name,
    (STRPTR)tag_id,
    NULL
};
