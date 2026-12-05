/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright (C) 2026 Adam Polkosnik */
/*
 * gmacprobe - find and describe the Mac Mini G4's built-in Ethernet (Apple
 * GMAC / Sun GEM) under AmigaOS 4.0. Diagnostic companion to gmac.device;
 * it does not need the driver. On a working Mac Mini G4 it shows the GMAC
 * at 02:0F.0 (106b:0032), MapInterrupt() = 57, and a BCM5221 PHY at MII
 * address 0 (ID 0040:61E4).
 *
 * Usage: gmacprobe [REGS] [ENABLECLOCK] [PHY]
 *
 *   (no options)  List PCI devices, show the GMAC's PCI configuration and
 *                 its Open Firmware node (MAC address, interrupt).
 *                 Reads only; safe.
 *   REGS          Also read GMAC registers. Refused while the GMAC clock is
 *                 off, because touching a clock-gated GMAC can freeze the
 *                 machine.
 *   ENABLECLOCK   Turn the GMAC clock on (UniNorth clock control, as Linux
 *                 does) and enable PCI memory decoding before reading.
 *   PHY           Also read the Ethernet PHY's ID and link status over the
 *                 MII bus. Needs REGS. Temporarily changes MIF_CFG.
 *
 * Built without the C library so it does not depend on newlib's version.
 */

#include <exec/exec.h>
#include <dos/dos.h>
#include <expansion/pci.h>
#include <proto/exec.h>
#include <proto/dos.h>
#include <proto/expansion.h>

#include "oftree.h"
#include "gmac_hw.h"

static const char __attribute__((used)) verstag[] = "$VER: gmacprobe 0.2 (4.12.2026)";

struct ExecIFace *IExec;
struct DOSIFace *IDOS;
struct PCIIFace *IPCI;

struct Library *DOSBase;
static struct Library *ExpBase;

enum { ARG_REGS, ARG_ENABLECLOCK, ARG_PHY, ARG_COUNT };

static void print_mac(const UBYTE *m)
{
    IDOS->Printf("%02lx:%02lx:%02lx:%02lx:%02lx:%02lx",
        (ULONG)m[0], (ULONG)m[1], (ULONG)m[2], (ULONG)m[3], (ULONG)m[4], (ULONG)m[5]);
}

static BOOL is_gmac(UWORD vendor, UWORD device)
{
    int i;
    if (vendor != APPLE_VENDOR_ID) return FALSE;
    for (i = 0; gmac_device_ids[i]; i++)
        if (gmac_device_ids[i] == device) return TRUE;
    return FALSE;
}

/* ---- PCI ---------------------------------------------------------------- */

static struct PCIDevice *list_pci(void)
{
    struct PCIDevice *gmac = NULL;
    ULONG i;

    IDOS->Printf("PCI devices:\n");
    for (i = 0; i < 64; i++)
    {
        struct PCIDevice *d = IPCI->FindDeviceTags(FDT_Index, i, TAG_DONE);
        UBYTE bus = 0, dev = 0, fn = 0;
        UWORD vid, did;
        ULONG cls;

        if (!d) break;
        vid = d->ReadConfigWord(PCI_VENDOR_ID);
        did = d->ReadConfigWord(PCI_DEVICE_ID);
        cls = d->ReadConfigLong(PCI_CLASS_REVISION) >> 8;
        d->GetAddress(&bus, &dev, &fn);
        IDOS->Printf("  %02lx:%02lx.%lx  %04lx:%04lx  class %06lx%s\n",
            (ULONG)bus, (ULONG)dev, (ULONG)fn, (ULONG)vid, (ULONG)did, cls,
            is_gmac(vid, did) ? "  <-- GMAC" : "");
        if (is_gmac(vid, did) && !gmac)
            gmac = d;
        else
            IPCI->FreeDevice(d);
    }
    if (i == 0)
        IDOS->Printf("  (none found)\n");
    return gmac;
}

static void show_pci_config(struct PCIDevice *d)
{
    UBYTE bus = 0, dev = 0, fn = 0;
    int b;

    d->GetAddress(&bus, &dev, &fn);
    IDOS->Printf("\nGMAC PCI configuration (%02lx:%02lx.%lx):\n", (ULONG)bus, (ULONG)dev, (ULONG)fn);
    IDOS->Printf("  command  %04lx  (memory %s, bus master %s)\n",
        (ULONG)d->ReadConfigWord(PCI_COMMAND),
        (d->ReadConfigWord(PCI_COMMAND) & PCI_COMMAND_MEMORY) ? "on" : "off",
        (d->ReadConfigWord(PCI_COMMAND) & PCI_COMMAND_MASTER) ? "on" : "off");
    IDOS->Printf("  status   %04lx\n", (ULONG)d->ReadConfigWord(PCI_STATUS));
    for (b = 0; b < 6; b++)
    {
        ULONG v = d->ReadConfigLong(PCI_BASE_ADDRESS_0 + 4 * b);
        if (v) IDOS->Printf("  BAR%ld     %08lx\n", (LONG)b, v);
    }
    IDOS->Printf("  int line %ld, pin %ld\n",
        (LONG)d->ReadConfigByte(PCI_INTERRUPT_LINE), (LONG)d->ReadConfigByte(PCI_INTERRUPT_PIN));
    IDOS->Printf("  MapInterrupt() = %ld\n", (LONG)d->MapInterrupt());
}

/* ---- Open Firmware tree --------------------------------------------------- */

static void show_irqs(const char *what, const struct OFDevice *n)
{
    ULONG i;
    IDOS->Printf("  %s interrupts:", what);
    if (!n->ofd_Interrupts || n->ofd_NumInterrupts == 0)
        IDOS->Printf(" none");
    for (i = 0; i < n->ofd_NumInterrupts && n->ofd_Interrupts; i++)
        IDOS->Printf(" %ld(sense %ld)", (LONG)n->ofd_Interrupts[i].opi_IRQLevel,
            (LONG)n->ofd_Interrupts[i].opi_Sense);
    if (n->ofd_InterrParent && n->ofd_InterrParent->ofd_Name)
        IDOS->Printf("  [parent %s]", n->ofd_InterrParent->ofd_Name);
    IDOS->Printf("\n");
}

static void show_node(struct OFTreeIFace *ofi, const struct OFDevice *n)
{
    const struct OFProperty *p;
    ULONG i;
    uint64 ci;

    IDOS->Printf("  node     %s\n", n->ofd_FullName ? n->ofd_FullName : (STRPTR)"?");
    IDOS->Printf("  name     %s, device_type %s, type tag %ld\n",
        n->ofd_Name ? n->ofd_Name : (STRPTR)"?", n->ofd_DevType ? n->ofd_DevType : (STRPTR)"?",
        (LONG)n->ofd_Type);
    for (i = 0; n->ofd_RegProp && i < n->ofd_RegPropLen / 4 && i < 10; i++)
        IDOS->Printf("%s%08lx", i ? " " : "  reg      ", n->ofd_RegProp[i]);
    if (n->ofd_RegProp) IDOS->Printf("\n");
    for (i = 0; n->ofd_AssignedAddressesProp && i < n->ofd_AssignedAddressesLen / 4 && i < 10; i++)
        IDOS->Printf("%s%08lx", i ? " " : "  assigned ", n->ofd_AssignedAddressesProp[i]);
    if (n->ofd_AssignedAddressesProp) IDOS->Printf("\n");
    show_irqs("OF", n);
    ci = ofi->ComputePCIInterrupt(n);
    IDOS->Printf("  ComputePCIInterrupt() = %08lx %08lx\n", (ULONG)(ci >> 32), (ULONG)ci);

    p = ofi->FindProperty(n, (STRPTR)"local-mac-address");
    if (!p) p = ofi->FindProperty(n, (STRPTR)"mac-address");
    if (p && p->ofp_Length >= 6)
    {
        IDOS->Printf("  MAC      ");
        print_mac(p->ofp_Prop);
        IDOS->Printf("  (%s)\n", p->ofp_Name);
    }
    else
        IDOS->Printf("  MAC      not in Open Firmware tree\n");

    IDOS->Printf("  properties:");
    for (i = 0; n->ofd_Properties && i < n->ofd_NumProperties; i++)
        IDOS->Printf(" %s(%ld)", n->ofd_Properties[i].ofp_Name, (LONG)n->ofd_Properties[i].ofp_Length);
    IDOS->Printf("\n");
}

/* ---- GMAC registers ------------------------------------------------------- */

static uint32 mif_read(volatile uint8 *regs, int phy, int reg)
{
    int limit;
    uint32 cmd = MIF_FRAME_ST | MIF_FRAME_OP_RD | ((uint32)phy << 23 & MIF_FRAME_PHYAD) |
                 ((uint32)reg << 18 & MIF_FRAME_REGAD) | MIF_FRAME_TAMSB;

    gem_wr(regs, MIF_FRAME, cmd);
    for (limit = 0; limit < 100000; limit++)
    {
        cmd = gem_rd(regs, MIF_FRAME);
        if (cmd & MIF_FRAME_TALSB)
            return cmd & MIF_FRAME_DATA;
    }
    return 0xffffffff; /* timeout */
}

static void show_regs(volatile uint8 *regs, BOOL phy)
{
    static const struct { uint32 off; const char *name; } r[] = {
        { GREG_SEBSTATE, "GREG_SEBSTATE" }, { GREG_CFG, "GREG_CFG" },
        { GREG_IMASK, "GREG_IMASK" }, { GREG_BIFCFG, "GREG_BIFCFG" },
        { GREG_SWRST, "GREG_SWRST" }, { TXDMA_CFG, "TXDMA_CFG" },
        { TXDMA_FSZ, "TXDMA_FSZ" }, { RXDMA_CFG, "RXDMA_CFG" },
        { RXDMA_FSZ, "RXDMA_FSZ" }, { MAC_TXCFG, "MAC_TXCFG" },
        { MAC_RXCFG, "MAC_RXCFG" }, { MAC_XIFCFG, "MAC_XIFCFG" },
        { MAC_ADDR0, "MAC_ADDR0" }, { MAC_ADDR1, "MAC_ADDR1" },
        { MAC_ADDR2, "MAC_ADDR2" }, { MIF_CFG, "MIF_CFG" },
        { PCS_DMODE, "PCS_DMODE" }, { 0, NULL }
    };
    int i;

    IDOS->Printf("\nGMAC registers at %08lx:\n", (ULONG)regs);
    for (i = 0; r[i].name; i++)
        IDOS->Printf("  %-14s %08lx\n", r[i].name, gem_rd(regs, r[i].off));
    IDOS->Printf("  MAC in registers: %04lx%04lx%04lx\n",
        gem_rd(regs, MAC_ADDR2) & 0xffff, gem_rd(regs, MAC_ADDR1) & 0xffff,
        gem_rd(regs, MAC_ADDR0) & 0xffff);

    if (phy)
    {
        uint32 saved = gem_rd(regs, MIF_CFG);
        uint32 cfg = saved & ~(MIF_CFG_PSELECT | MIF_CFG_POLL | MIF_CFG_BBMODE | MIF_CFG_MDI1);
        int a, found = 0;

        gem_wr(regs, MIF_CFG, cfg | MIF_CFG_MDI0);
        IDOS->Printf("\nMII scan (MIF_CFG %08lx -> %08lx):\n", saved, gem_rd(regs, MIF_CFG));
        for (a = 0; a < 32; a++)
        {
            uint32 bmcr = mif_read(regs, a, MII_BMCR);
            if (bmcr == 0xffff || bmcr == 0xffffffff) continue;
            found++;
            mif_read(regs, a, MII_BMSR); /* link bit is latched; read twice */
            IDOS->Printf("  PHY %2ld: BMCR %04lx BMSR %04lx ID %04lx:%04lx ADV %04lx LPA %04lx\n",
                (LONG)a, bmcr, mif_read(regs, a, MII_BMSR),
                mif_read(regs, a, MII_PHYSID1), mif_read(regs, a, MII_PHYSID2),
                mif_read(regs, a, MII_ADVERTISE), mif_read(regs, a, MII_LPA));
        }
        if (!found) IDOS->Printf("  no PHY answered\n");
        gem_wr(regs, MIF_CFG, saved);
    }
}

/* ---- main ----------------------------------------------------------------- */

int32 _start(STRPTR argstr, int32 arglen, struct ExecBase *sysbase)
{
    LONG args[ARG_COUNT] = { 0, 0, 0 };
    struct RDArgs *rda = NULL;
    struct PCIDevice *gmac = NULL;
    struct OFTreeIFace *ofi = NULL;
    volatile uint32 *uni = NULL;
    const struct OFDevice *enet = NULL;
    int32 rc = RETURN_FAIL;

    (void)argstr; (void)arglen;
    IExec = (struct ExecIFace *)sysbase->MainInterface;
    IExec->Obtain();

    if (!(DOSBase = IExec->OpenLibrary("dos.library", 50))) goto out;
    if (!(IDOS = (struct DOSIFace *)IExec->GetInterface(DOSBase, "main", 1, NULL))) goto out;
    if (!(rda = IDOS->ReadArgs("REGS/S,ENABLECLOCK/S,PHY/S", args, NULL)))
    {
        IDOS->PrintFault(IDOS->IoErr(), "gmacprobe");
        goto out;
    }

    IDOS->Printf("gmacprobe 0.1 - Apple GMAC (Sun GEM) probe\n\n");

    if ((ExpBase = IExec->OpenLibrary("expansion.library", 50)) &&
        (IPCI = (struct PCIIFace *)IExec->GetInterface(ExpBase, "pci", 1, NULL)))
    {
        gmac = list_pci();
        if (gmac) show_pci_config(gmac);
        else IDOS->Printf("\nNo GMAC on the PCI bus as seen by expansion.library.\n");
    }
    else
        IDOS->Printf("Could not open expansion.library's PCI interface.\n");

    IExec->Forbid();
    ofi = (struct OFTreeIFace *)IExec->OpenResource("oftree.resource");
    IExec->Permit();
    if (ofi)
    {
        const struct OFDevice *un, *ata;
        ofi->Obtain();

        IDOS->Printf("\nOpen Firmware tree (oftree.resource):\n");
        if ((un = ofi->FindFirstByName((STRPTR)"uni-n")) && un->ofd_RegProp)
        {
            uni = (volatile uint32 *)un->ofd_RegProp[0];
            IDOS->Printf("  uni-n at %08lx, clock control %08lx (GMAC clock %s)\n", (ULONG)uni,
                uni[UNI_N_CLOCK_CNTL / 4], (uni[UNI_N_CLOCK_CNTL / 4] & UNI_N_CLOCK_CNTL_GMAC) ? "on" : "off");
        }
        else
            IDOS->Printf("  uni-n node not found\n");

        /* The ATA controller's interrupt is known (macminiide.device uses 55),
           so its OF value shows how OF numbers map to AmigaOS numbers. */
        if ((ata = ofi->FindFirstByTag(OFDT_ATA6_CONTROLLER)))
            show_irqs("ATA (AmigaOS uses 55)", ata);

        enet = ofi->FindFirstByTag(OFDT_ENET_NETWORK);
        if (!enet) enet = ofi->FindFirstByName((STRPTR)"ethernet");
        if (enet)
        {
            IDOS->Printf("\nEthernet node:\n");
            show_node(ofi, enet);
        }
        else
            IDOS->Printf("  no ethernet node found\n");
    }
    else
    {
        IDOS->Printf("\noftree.resource not available: not the Mac Mini 4.0 kernel.\n"
                     "Treating the GMAC as a plain PCI device (emulator or other machine).\n");
        if (gmac)
            IDOS->Printf("  PCI interrupt mapped by expansion.library: %lu\n", gmac->MapInterrupt());
    }

    if (args[ARG_REGS])
    {
        /* Without oftree.resource there is no UniNorth clock to worry about */
        BOOL clock_on = uni ? (uni[UNI_N_CLOCK_CNTL / 4] & UNI_N_CLOCK_CNTL_GMAC) != 0 : (ofi == NULL);

        if (!gmac)
            IDOS->Printf("\nREGS: no GMAC PCI device, cannot find registers.\n");
        else if (!clock_on && !args[ARG_ENABLECLOCK])
            IDOS->Printf("\nREGS: the GMAC clock is off. Reading registers now could freeze the\n"
                         "machine. Run again with ENABLECLOCK to switch it on first.\n");
        else
        {
            volatile uint8 *regs;
            if (!clock_on)
            {
                if (!uni) { IDOS->Printf("\nREGS: uni-n not found, cannot enable clock.\n"); goto done; }
                uni[UNI_N_CLOCK_CNTL / 4] |= UNI_N_CLOCK_CNTL_GMAC;
                (void)uni[UNI_N_CLOCK_CNTL / 4];
                IDOS->Delay(2);
                IDOS->Printf("\nGMAC clock enabled (clock control now %08lx).\n", uni[UNI_N_CLOCK_CNTL / 4]);
            }
            if (!(gmac->ReadConfigWord(PCI_COMMAND) & PCI_COMMAND_MEMORY))
            {
                if (!args[ARG_ENABLECLOCK])
                {
                    IDOS->Printf("\nREGS: PCI memory decoding is off; run with ENABLECLOCK.\n");
                    goto done;
                }
                gmac->WriteConfigWord(PCI_COMMAND, gmac->ReadConfigWord(PCI_COMMAND) | PCI_COMMAND_MEMORY);
            }
            if (!ofi)
            {
                struct PCIResourceRange *bar = gmac->GetResourceRange(0);
                if (!bar) { IDOS->Printf("\nREGS: no resource range for BAR0.\n"); goto done; }
                IDOS->Printf("\nBAR0: cpu %08lx, physical %08lx, size %08lx\n",
                    bar->BaseAddress, bar->Physical, bar->Size);
                show_regs((volatile uint8 *)bar->BaseAddress, args[ARG_PHY] != 0);
                gmac->FreeResourceRange(bar);
            }
            else
            {
                regs = (volatile uint8 *)(gmac->ReadConfigLong(PCI_BASE_ADDRESS_0) & PCI_BASE_ADDRESS_MEM_MASK);
                show_regs(regs, args[ARG_PHY] != 0);
            }
        }
    }
    else if (args[ARG_PHY])
        IDOS->Printf("\nPHY needs REGS.\n");

done:
    IDOS->Printf("\nDone.\n");
    rc = RETURN_OK;

out:
    if (ofi) ofi->Release();
    if (gmac) IPCI->FreeDevice(gmac);
    if (IPCI) IExec->DropInterface((struct Interface *)IPCI);
    if (ExpBase) IExec->CloseLibrary(ExpBase);
    if (rda) IDOS->FreeArgs(rda);
    if (IDOS) IExec->DropInterface((struct Interface *)IDOS);
    if (DOSBase) IExec->CloseLibrary(DOSBase);
    IExec->Release();
    return rc;
}
