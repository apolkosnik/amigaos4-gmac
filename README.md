# gmac.device: built-in Ethernet for AmigaOS 4 on the Mac Mini G4

This is a SANA-II network driver for the Apple GMAC (Sun GEM) Ethernet chip
in the Mac Mini G4 (PCI ID `106b:0032`). It was written for the AmigaOS 4.0
Mac Mini port (kernel 52.x), which has no driver of its own for the built-in
port, and runs under AmigaOS 4.1 as well.
It works with the Roadshow TCP/IP stack that comes with AmigaOS 4.

**Status:** version 0.8 works on a real Mac Mini G4: the link
comes up at 100 Mbit/s full duplex and Roadshow gets an address by DHCP.
Version 0.9 adds gigabit links: on the 17" PowerBook G4 (PowerBook5,7,
Marvell 88E1111 PHY) under a netbooted AmigaOS 4.1, on a gigabit
switch port, Roadshow gets an address by DHCP. Version 0.10 reads the
Ethernet address from the boot ROM, so a machine booted from disk keeps
its own address (and its DHCP lease); the log file can be read while the
driver runs. Version 0.11 copies packets with Roadshow's native hook, which
takes less processor time, and no longer stops under very heavy traffic; it
has run on the PowerBook only so far. The driver has been tested on these two
machines only, so treat it
as experimental.

## Installing

1. Copy `gmac.device` to `DEVS:Networks/`.
2. Create `DEVS:NetInterfaces/GMAC` with this content:

       device=gmac.device
       unit=0
       configure=dhcp

3. With the cable plugged in, start it from a Shell and check it:

       AddNetInterface DEVS:NetInterfaces/GMAC
       ShowNetStatus

The standard AmigaOS 4 `Startup-Sequence` runs `AddNetInterface` on everything in `DEVS:NetInterfaces/`, so once
the steps above work, the port comes up at every boot from a hard disk.

### Booting from a CD

On the 4.0 Mac Mini, starting Roadshow from a CD's `Startup-Sequence`
(before Workbench) left the USB keyboard and mouse dead, even with this
driver switched off. Starting it by hand from a Shell after boot works.
Keep the settings file somewhere other than `DEVS:NetInterfaces/` on a CD,
for example `SYS:Storage/NetInterfaces/GMAC`.

## Settings

Set these with `SetEnv` before `AddNetInterface` (`SetEnv SAVE` keeps them
across reboots on a hard disk).

| Variable | Effect |
|---|---|
| `GMAC_DEBUG=1` | Write a log. |
| `GMAC_LOG=<file>` | Where the log goes (default `RAM:gmac.log`). The file is opened shared, so `Type` can read it while the driver runs. A console window, such as `CON:0/30/700/300/gmaclog`, shows each line as it happens and survives a freeze long enough to photograph. |
| `GMAC_IRQ=<n>` | Use this AmigaOS interrupt number. The default comes from `MapInterrupt()`; it is 57 (OpenPIC 41 + 16) on the Mac Mini. |
| `GMAC_POLL=<ms>` | Check the chip every *n* ms, for example `20`, instead of waiting for interrupts. |
| `GMAC_MAC=00:11:22:33:44:55` | Use this Ethernet address instead of the one from Open Firmware. |
| `GMAC_OFF=1` | Do not touch the hardware (opening the device fails). |

If frames arrive but no interrupt is ever seen, the driver switches to
polling every 20 ms by itself. If interrupts arrive faster than the system
can handle them, it masks the chip's interrupts and polls instead.

## gmacprobe

A read-only diagnostic tool. It does not need the driver.

    gmacprobe                       PCI devices, the GMAC's PCI set-up, its
                                    Open Firmware entry (MAC address)
    gmacprobe REGS ENABLECLOCK PHY  also the chip registers and the PHY

On a working Mac Mini the PHY is a Broadcom BCM5221 at MII address 0
(ID `0040:61E4`).

## Building

The code uses no C library (`-nostdlib`), so it does not depend on the
newlib version of the machine it runs on. With an adtools
`ppc-amigaos-gcc` cross-compiler and the AmigaOS 4 SDK headers:

    make CC=ppc-amigaos-gcc

Version 0.9 was built with gcc 11.3.0 and binutils 2.23.2 (adtools),
against SDK 54.25, with no warnings. A ready-made toolchain is in the
`walkero/amigagccondocker` Docker image. On AmigaOS 4.1 with the SDK
installed, `make CC=gcc` should work.

| File | What it is |
|---|---|
| `src/gmac_device.c` | The SANA-II driver. |
| `src/gmacprobe.c` | The probe tool. |
| `src/gmac_off.c` | `gmac_off.kmod`, an optional kernel module that keeps the driver off (see below). |
| `include/gmac_hw.h` | GMAC registers, descriptors and little-endian access helpers. |
| `include/oftree.h` | The 4.0 Mac Mini kernel's private `oftree.resource` interface. |

## How it works

- **Chip programming** follows the GEM programming model as used by the
  Linux `sungem` driver: reset, MII PHY access through the MIF, 32 transmit
  and 64 receive descriptors with 2 KB buffers, MAC set-up, and Apple's
  errata bits. The PCS and MIF interrupts are masked (the Mac Mini uses an
  MII PHY, so the PCS is unused).
- **Platform access** follows the 4.0 Mac Mini's own
  `macminiide.device.kmod`, whose debug information shows its structures
  and calls:
  - `IExec->OpenResource("oftree.resource")` returns an interface to the
    kernel's copy of the Open Firmware tree. It gives the MAC address
    (`local-mac-address`).
  - The UniNorth bridge is found by its OF name `uni-n`; its first `reg`
    value is its physical address. The driver switches on the GMAC clock
    (bit `0x02` at offset `0x20`) if Open Firmware left it off.
  - The interrupt comes from the PCI interface's `MapInterrupt()`. The Mac
    Mini's OF tree has no `interrupts` property for the GMAC.
  - Physical addresses for DMA come from `IMMU->GetPhysicalAddress()`
    in supervisor mode.
- **SANA-II buffer functions.** Roadshow's `S2_CopyToBuff` and
  `S2_CopyFromBuff` functions are 68k code. The driver checks each with
  `IsNative()` and runs 68k ones through `EmulateTags()` (A0 = to,
  A1 = from, D0 = length). Calling them directly as PowerPC code freezes
  the machine on the first packet. Since 0.11 the driver takes the native
  hook that Roadshow offers with `S2_SANA2HOOK` instead (its object is the
  request's `ios2_Data`); the functions stay for stacks without one. On a
  833 MHz PowerBook G4, 5000 full packets a second cost 40 % of the
  processor to receive (45 % before) and 20 % to send (23 %).
- **Receive ring.** The chip never gets the last four of the 64 receive
  descriptors. Up to 0.10 it could fill all of them; full then looked like
  empty, and the network stayed dead until the interface was restarted
  (seen at 20000 packets a second). 0.11 took 40000 a second without
  stopping.
- **4.0 compatibility.** Every exec, MMU, DOS and PCI call was checked
  against the vector offsets in the 4.0 kernel and modules, and the layouts
  of ExecBase, Interrupt, IORequest, Library and PCIResourceRange against
  their 4.0 debug information.

### Other machines

When `oftree.resource` is missing (any kernel other than the 4.0 Mac Mini
one), the driver and `gmacprobe` treat the chip as a plain PCI card: no
UniNorth clock, registers from `GetResourceRange(0)`, interrupt from
`MapInterrupt()`. If the chip has no Ethernet address, a locally
administered one (`02:47:4d:41:43:01`) is used unless `GMAC_MAC` is set.

The Ethernet address comes from, in this order: `GMAC_MAC`; Open Firmware's
`local-mac-address` (with `oftree.resource`); the boot ROM; the chip's
address registers; the local one above. In the boot ROM of the Mac Mini G4
and the PowerBook5,7 the byte at `0xFFF03F80` is `0xEA`, followed by the
six address bytes; the driver uses them only if that tag is there and the
address is a plain unicast one. The chip's registers hold the address only
if Open Firmware used the network (a netboot); after a boot from disk they
hold noise, which before 0.10 gave the machine a new address, and so a new
DHCP lease, on each boot.
This mode is meant for QEMU's emulated GMAC (`-device sungem`) under
AmigaOS 4.1 on an emulated Pegasos 2, but has not been tried yet.

### Keeping the driver off at boot

`gmac.device` also refuses to start when a resident tag named `gmac.off`
exists. `gmac_off.kmod` provides one; listed as a `MODULE` in a Kicklayout
entry, it gives a boot option without the driver. This is optional; the
`GMAC_OFF` variable does the same once the system is up.

## Known gaps

- The PHY is not reset through the KeyLargo GPIO as Linux does; the driver
  relies on Open Firmware leaving it working, and logs it if no PHY answers.
- Multicast is all-or-nothing: any multicast subscription accepts all
  multicast frames.
- No checksum offload, no per-type statistics.
- No power management or sleep.

## License

GNU General Public License, version 2 or (at your option) any later
version (GPL-2.0-or-later). The full text of version 2 is in
[LICENSE](LICENSE). The chip programming follows the Linux `sungem`
driver, which is GPL-2.0.

Copyright (C) 2026 Adam Polkosnik
