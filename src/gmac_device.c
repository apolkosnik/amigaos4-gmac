/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright (C) 2026 Adam Polkosnik */
/*
 * gmac.device - SANA-II driver for the Apple GMAC (Sun GEM) Ethernet in the
 * Mac Mini G4, for the AmigaOS 4.0 Mac Mini port (kernel 52.x).
 *
 * Works on a real Mac Mini G4 (0.8: 100 Mbit/s full duplex, DHCP through
 * Roadshow); tested on one machine so far. Hardware programming follows the
 * GEM programming model as used by the Linux sungem driver; platform access
 * (oftree.resource, UniNorth clock, physical addresses) mirrors what the
 * 4.0 Mac Mini's own macminiide.device.kmod does. The interrupt comes from
 * the PCI interface's MapInterrupt() (57 on the Mac Mini). Roadshow's
 * SANA-II buffer copy functions are 68k code and are run through
 * EmulateTags(), unless the stack installs a native hook with
 * S2_SANA2HOOK (see buf_copy()).
 *
 * Only exec/DOS/expansion functions that 4.0 drivers are known to call are
 * used, and no C library, so the binary does not depend on 4.1 components.
 *
 * Environment variables (all optional, read when the unit starts):
 *   GMAC_DEBUG=1             write a log (RAM:gmac.log unless GMAC_LOG is set)
 *   GMAC_LOG=<file>          log file; a CON: window shows each line at once
 *   GMAC_OFF=1               do not touch the hardware (opening fails)
 *   GMAC_IRQ=<n>             AmigaOS interrupt number to use
 *   GMAC_POLL=<ms>           poll every <ms> instead of relying on interrupts
 *   GMAC_MAC=xx:xx:xx:xx:xx:xx  station address to use
 */

#include <exec/exec.h>
#include <exec/devices.h>
#include <exec/errors.h>
#include <exec/resident.h>
#include <exec/interrupts.h>
#include <exec/exectags.h>
#include <exec/interfaces.h>
#include <exec/emulation.h>
#include <devices/sana2.h>
#include <devices/newstyle.h>
#include <devices/timer.h>
#include <dos/dos.h>
#include <dos/dostags.h>
#include <dos/var.h>
#include <expansion/pci.h>
#include <proto/exec.h>
#include <proto/dos.h>
#include <proto/expansion.h>

#include <stddef.h>

#include "oftree.h"
#include "gmac_hw.h"

#define DEVNAME   "gmac.device"
#define VERSION   0
#define REVISION  11
#define VSTRING   "gmac.device 0.11 (29.12.2026)"

#define TX_RING        32      /* must match TXDMA_CFG_RINGSZ_32 */
#define RX_RING        64      /* must match RXDMA_CFG_RINGSZ_64 */
#define BUF_SIZE       2048
#define RX_OFFSET      2       /* first byte offset, keeps IP header aligned */
#define ETH_HLEN       14
#define ETH_MTU        1500
#define ETH_MAXFRAME   (ETH_HLEN + ETH_MTU)
#define ETH_MINFRAME   60
#define RXDCTRL_FRESH  ((((uint32)(BUF_SIZE - RX_OFFSET)) << 16 & RXDCTRL_BUFSZ) | RXDCTRL_OWN)

#define DEFAULT_IRQ    57      /* OpenPIC 41 (usual GMAC source) + 16 */
#define ATA_AMIGA_IRQ  55      /* what macminiide.device uses for OpenPIC 39 */

int32 _start(void) { return -1; }

/* ---------------------------------------------------------------------- */

struct Opener
{
    struct MinNode node;
    struct MinList read_list;
    struct MinList orphan_list;
    struct MinList event_list;
    APTR rx_copy;   /* S2_CopyToBuff: 68k or native, see buf_copy() */
    APTR tx_copy;   /* S2_CopyFromBuff */
    struct Hook *hook;            /* S2_SANA2HOOK: native code, or NULL */
    BOOL hook_rx, hook_tx;        /* the methods it knows */
    BOOL prom;
};

struct GMACUnit
{
    struct Unit u;
    struct SignalSemaphore lock;
    struct MinList openers;
    struct MinList pending_writes;

    struct Task *task;
    struct MsgPort *port;
    struct Task *parent;
    int8 parent_sig;
    BOOL init_ok;
    volatile BOOL stop;

    /* hardware */
    struct PCIDevice *pcidev;
    BOOL pci_locked;
    volatile uint8 *regs;
    volatile uint32 *uni;
    BOOL clock_was_on;
    BOOL generic;                 /* no oftree.resource: plain PCI (QEMU etc.) */
    struct PCIResourceRange *bar;
    int phy;

    /* interrupt */
    struct Interrupt irq;
    ULONG irq_num;
    BOOL irq_installed;
    int8 irq_sig;
    volatile uint32 irq_status;
    volatile uint32 irq_count;
    volatile uint32 irq_burst;    /* interrupts since the unit task last ran */
    volatile BOOL irq_storm;       /* handler masked the chip: too many interrupts */
    uint32 poll_ms;
    uint32 rx_without_irq;

    /* timer */
    struct MsgPort *tport;
    struct TimeRequest *treq;
    BOOL timer_open, timer_busy;
    uint32 ms_since_link;

    /* DMA */
    APTR dma_raw;
    struct gem_desc *txd, *rxd;
    uint32 txd_phys, rxd_phys;
    uint8 *txbuf[TX_RING], *rxbuf[RX_RING];
    uint32 txbuf_phys[TX_RING], rxbuf_phys[RX_RING];
    uint32 tx_new, tx_old, rx_new;

    /* state */
    uint8 dev_addr[6], cur_addr[6];
    BOOL configured, online, link_up, full_duplex;
    uint32 speed;
    uint32 mcast_count;
    uint32 rx_cfg;
    struct Sana2DeviceStats stats;
};

struct GMACBase
{
    struct Device dev;
    BPTR seglist;
    struct SignalSemaphore lock;
    struct GMACUnit *unit;
};

struct ExecIFace *IExec;
struct DOSIFace *IDOS;
struct PCIIFace *IPCI;
struct MMUIFace *IMMU;
struct Library *DOSBase;
static struct Library *ExpBase;
static struct OFTreeIFace *IOFT;
static struct GMACBase *gbase;
static struct GMACUnit *gunit;
static BPTR logfh;

/* the log, emptied, with a shared lock so it can be read (Type, a copy)
 * while the driver runs; MODE_NEWFILE would lock it exclusively */
static BPTR open_log(CONST_STRPTR name)
{
    BPTR fh = IDOS->Open(name, MODE_READWRITE);
    if (fh && !IDOS->ChangeFileSize(fh, 0, OFFSET_BEGINNING))
    {
        IDOS->Close(fh);
        fh = IDOS->Open(name, MODE_NEWFILE);
    }
    return fh;
}

/* ---------------------------------------------------------------------- */
/* Small helpers (no C library)                                           */

void *memset(void *d, int c, size_t n)
{
    uint8 *p = d;
    while (n--) *p++ = (uint8)c;
    return d;
}

void *memcpy(void *d, const void *s, size_t n)
{
    uint8 *p = d;
    const uint8 *q = s;
    while (n--) *p++ = *q++;
    return d;
}

static void new_list(struct MinList *l)
{
    l->mlh_Head = (struct MinNode *)&l->mlh_Tail;
    l->mlh_Tail = NULL;
    l->mlh_TailPred = (struct MinNode *)&l->mlh_Head;
}

#define LIST_EMPTY(l)  ((l)->mlh_TailPred == (struct MinNode *)(l))
#define FOR_LIST(l, n, nx) for ((n) = (APTR)(l)->mlh_Head; ((nx) = (APTR)((struct MinNode *)(n))->mln_Succ); (n) = (nx))

#define LOG(fmt, ...) do { \
    IExec->DebugPrintF("gmac: " fmt, ##__VA_ARGS__); \
    if (logfh) { IDOS->FPrintf(logfh, fmt, ##__VA_ARGS__); IDOS->FFlush(logfh); } \
} while (0)

static uint32 parse_num(const char *s)
{
    uint32 v = 0;
    while (*s >= '0' && *s <= '9') v = v * 10 + (uint32)(*s++ - '0');
    return v;
}

static int hexval(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

static BOOL parse_mac(const char *s, uint8 *mac)
{
    int i;
    for (i = 0; i < 6; i++)
    {
        int h = hexval(s[0]), l = hexval(s[1]);
        if (h < 0 || l < 0) return FALSE;
        mac[i] = (uint8)(h << 4 | l);
        s += 2;
        if (i < 5) { if (*s != ':' && *s != '-') return FALSE; s++; }
    }
    return TRUE;
}

static BOOL get_env(const char *name, char *buf, int32 size)
{
    return IDOS && IDOS->GetVar(name, buf, size, GVF_GLOBAL_ONLY) > 0;
}

static uint32 virt_to_phys(APTR p)
{
    APTR stack = IExec->SuperState();
    uint32 phys = (uint32)IMMU->GetPhysicalAddress(p);
    if (stack) IExec->UserState(stack);
    return phys;
}

static BOOL addr_is_zero(const uint8 *a)
{
    return !(a[0] | a[1] | a[2] | a[3] | a[4] | a[5]);
}

/* The Ethernet address in the boot ROM: on the Mac mini G4 and the
 * PowerBook5,7 a record at 0xFFF03F80 holds the tag byte 0xEA followed by
 * the six address bytes. Open Firmware takes local-mac-address from there;
 * the chip's own address registers hold it only after Open Firmware has
 * used the network (netboot), and noise after a disk boot. */
#define ROM_MAC_TAG_ADDR 0xfff03f80u
#define ROM_MAC_TAG      0xea

static BOOL rom_mac(uint8 *mac)
{
    const volatile uint8 *p = (const volatile uint8 *)ROM_MAC_TAG_ADDR;
    uint8 a[6];
    int i, ones = 1;

    if (IMMU->GetMemoryAttrs((APTR)p, 0) & MEMATTRF_NOT_MAPPED)
        return FALSE;
    if (p[0] != ROM_MAC_TAG)
        return FALSE;
    for (i = 0; i < 6; i++)
    {
        a[i] = p[1 + i];
        if (a[i] != 0xff) ones = 0;
    }
    if (addr_is_zero(a) || ones || (a[0] & 1))
        return FALSE;
    memcpy(mac, a, 6);
    return TRUE;
}

/* ---------------------------------------------------------------------- */
/* MII                                                                    */

static uint32 mii_read(struct GMACUnit *u, int reg)
{
    int limit;
    uint32 cmd = MIF_FRAME_ST | MIF_FRAME_OP_RD | ((uint32)u->phy << 23 & MIF_FRAME_PHYAD) |
                 ((uint32)reg << 18 & MIF_FRAME_REGAD) | MIF_FRAME_TAMSB;
    gem_wr(u->regs, MIF_FRAME, cmd);
    for (limit = 0; limit < 100000; limit++)
    {
        cmd = gem_rd(u->regs, MIF_FRAME);
        if (cmd & MIF_FRAME_TALSB) return cmd & MIF_FRAME_DATA;
    }
    return 0xffff;
}

static void mii_write(struct GMACUnit *u, int reg, uint32 val)
{
    int limit;
    uint32 cmd = MIF_FRAME_ST | MIF_FRAME_OP_WR | ((uint32)u->phy << 23 & MIF_FRAME_PHYAD) |
                 ((uint32)reg << 18 & MIF_FRAME_REGAD) | MIF_FRAME_TAMSB | (val & MIF_FRAME_DATA);
    gem_wr(u->regs, MIF_FRAME, cmd);
    for (limit = 0; limit < 100000; limit++)
        if (gem_rd(u->regs, MIF_FRAME) & MIF_FRAME_TALSB) return;
}

/* ---------------------------------------------------------------------- */
/* MAC control                                                            */

static void mac_rxtx_disable(struct GMACUnit *u)
{
    int i;
    gem_wr(u->regs, MAC_RXCFG, gem_rd(u->regs, MAC_RXCFG) & ~MAC_RXCFG_ENAB);
    gem_wr(u->regs, MAC_TXCFG, gem_rd(u->regs, MAC_TXCFG) & ~MAC_TXCFG_ENAB);
    for (i = 0; i < 10000; i++)
        if (!((gem_rd(u->regs, MAC_RXCFG) & MAC_RXCFG_ENAB) || (gem_rd(u->regs, MAC_TXCFG) & MAC_TXCFG_ENAB)))
            break;
}

static void mac_apply(struct GMACUnit *u)
{
    /* MAC must be disabled while its configuration changes */
    BOOL prom = FALSE;
    struct Opener *o, *nx;
    int i;

    mac_rxtx_disable(u);

    FOR_LIST(&u->openers, o, nx) if (o->prom) prom = TRUE;
    u->rx_cfg = MAC_RXCFG_SFCS | MAC_RXCFG_HFE | (prom ? MAC_RXCFG_PROM : 0);
    for (i = 0; i < 16; i++)
        gem_wr(u->regs, MAC_HASH0 + 4 * i, u->mcast_count ? 0xffff : 0);

    gem_wr(u->regs, MAC_ADDR0, (u->cur_addr[4] << 8) | u->cur_addr[5]);
    gem_wr(u->regs, MAC_ADDR1, (u->cur_addr[2] << 8) | u->cur_addr[3]);
    gem_wr(u->regs, MAC_ADDR2, (u->cur_addr[0] << 8) | u->cur_addr[1]);

    gem_wr(u->regs, MAC_TXCFG, u->full_duplex ? (MAC_TXCFG_ICS | MAC_TXCFG_ICOLL) : 0);
    gem_wr(u->regs, MAC_XIFCFG, MAC_XIFCFG_OE | (u->full_duplex ? 0 : MAC_XIFCFG_DISE) |
                                (u->speed == 1000 ? MAC_XIFCFG_GMII : 0));
    gem_wr(u->regs, MAC_MCCFG, 0);
    gem_wr(u->regs, MAC_RXCFG, u->rx_cfg);

    if (u->online)
    {
        gem_wr(u->regs, MAC_TXCFG, gem_rd(u->regs, MAC_TXCFG) | MAC_TXCFG_ENAB);
        gem_wr(u->regs, MAC_RXCFG, u->rx_cfg | MAC_RXCFG_ENAB);
    }
}

/* ---------------------------------------------------------------------- */
/* Hardware bring-up                                                      */

static const struct OFDevice *find_enet_node(void)
{
    const struct OFDevice *n = IOFT->FindFirstByTag(OFDT_ENET_NETWORK);
    if (!n) n = IOFT->FindFirstByName((STRPTR)"ethernet");
    return n;
}

static ULONG pick_irq(const struct OFDevice *enet)
{
    char buf[16];
    const struct OFDevice *ata;
    ULONG offset = 16;

    if (get_env("GMAC_IRQ", buf, sizeof(buf)))
        return parse_num(buf);
    if (!IOFT)
        return DEFAULT_IRQ;

    /* Fallback only, used when MapInterrupt() gives nothing: work out the
       OF -> AmigaOS numbering from the ATA controller, whose AmigaOS number
       (55) is known from macminiide.device. On the tested Mac Mini neither
       the ATA nor the GMAC node has an interrupts property, and
       MapInterrupt() gives 57, so this path is not used there. */
    if ((ata = IOFT->FindFirstByTag(OFDT_ATA6_CONTROLLER)) &&
        ata->ofd_Interrupts && ata->ofd_NumInterrupts &&
        ata->ofd_Interrupts[0].opi_IRQLevel <= ATA_AMIGA_IRQ)
        offset = ATA_AMIGA_IRQ - ata->ofd_Interrupts[0].opi_IRQLevel;

    if (enet && enet->ofd_Interrupts && enet->ofd_NumInterrupts)
        return enet->ofd_Interrupts[0].opi_IRQLevel + offset;
    return DEFAULT_IRQ;
}

static int32 irq_handler(struct ExceptionContext *ctx, struct ExecBase *sysbase, struct GMACUnit *u)
{
    uint32 st;
    (void)ctx; (void)sysbase;

    if (!u->regs) return 0;
    st = gem_rd(u->regs, GREG_STAT);           /* read clears */
    if (!(st & (GREG_STAT_WANTED | GREG_STAT_PCS | GREG_STAT_MIF)))
        return 0;                              /* not ours (shared line) */

    /* Storm guard: the unit task resets irq_burst whenever it runs. If it
       cannot run because interrupts keep arriving, mask the chip and let
       the task fall back to polling, instead of freezing the machine. */
    if (++u->irq_burst > 20000)
    {
        gem_wr(u->regs, GREG_IMASK, 0xffffffff);
        u->irq_storm = TRUE;
        IExec->Signal(u->task, 1UL << u->irq_sig);
        return 1;
    }

    /* Summary bits stay set until their source registers are read */
    if (st & (GREG_STAT_TXMAC | GREG_STAT_MAC)) (void)gem_rd(u->regs, MAC_TXSTAT);
    if (st & (GREG_STAT_RXMAC | GREG_STAT_MAC)) (void)gem_rd(u->regs, MAC_RXSTAT);
    if (st & GREG_STAT_MAC)    (void)gem_rd(u->regs, MAC_CSTAT);
    if (st & GREG_STAT_MIF)    (void)gem_rd(u->regs, MIF_STATUS);
    if (st & GREG_STAT_PCS)  { (void)gem_rd(u->regs, PCS_ISTAT); (void)gem_rd(u->regs, PCS_MIISTAT); }
    if (st & GREG_STAT_PCIERR) (void)gem_rd(u->regs, GREG_PCIESTAT);

    u->irq_status |= st;
    u->irq_count++;
    IExec->Signal(u->task, 1UL << u->irq_sig);
    return 1;
}

static BOOL alloc_dma(struct GMACUnit *u)
{
    uint8 *p;
    int i;
    uint32 size = 4096 + (TX_RING + RX_RING) * BUF_SIZE;

    /* Every buffer is 2K and 2K-aligned inside a 4K-aligned block, so none
       crosses a page boundary and each needs only one physical lookup. */
    if (!(u->dma_raw = IExec->AllocVec(size + 4096, MEMF_PUBLIC | MEMF_CLEAR)))
        return FALSE;
    p = (uint8 *)(((uint32)u->dma_raw + 4095) & ~4095UL);

    u->txd = (struct gem_desc *)p;              /* 32 * 16 = 512 bytes */
    u->rxd = (struct gem_desc *)(p + 2048);     /* 64 * 16 = 1024 bytes */
    u->txd_phys = virt_to_phys(u->txd);
    u->rxd_phys = virt_to_phys(u->rxd);
    p += 4096;
    for (i = 0; i < TX_RING; i++, p += BUF_SIZE)
    {
        u->txbuf[i] = p;
        u->txbuf_phys[i] = virt_to_phys(p);
    }
    for (i = 0; i < RX_RING; i++, p += BUF_SIZE)
    {
        u->rxbuf[i] = p;
        u->rxbuf_phys[i] = virt_to_phys(p);
    }
    LOG("DMA: txd %08lx rxd %08lx (phys %08lx %08lx)\n", (ULONG)u->txd, (ULONG)u->rxd, u->txd_phys, u->rxd_phys);
    return u->txd_phys && u->rxd_phys;
}

static void init_rings(struct GMACUnit *u)
{
    int i;
    for (i = 0; i < TX_RING; i++)
    {
        le_st(&u->txd[i].ctl_lo, 0);
        le_st(&u->txd[i].ctl_hi, 0);
        le_st(&u->txd[i].buf_lo, 0);
        le_st(&u->txd[i].buf_hi, 0);
    }
    for (i = 0; i < RX_RING; i++)
    {
        le_st(&u->rxd[i].buf_lo, u->rxbuf_phys[i]);
        le_st(&u->rxd[i].buf_hi, 0);
        le_st(&u->rxd[i].ctl_hi, 0);
        le_st(&u->rxd[i].ctl_lo, RXDCTRL_FRESH);
    }
    cache_flush(u->txd, TX_RING * sizeof(struct gem_desc));
    cache_flush(u->rxd, RX_RING * sizeof(struct gem_desc));
    u->tx_new = u->tx_old = u->rx_new = 0;
}

static BOOL chip_reset(struct GMACUnit *u)
{
    int i;
    gem_wr(u->regs, GREG_IMASK, 0xffffffff);
    gem_wr(u->regs, GREG_SWRST, GREG_SWRST_TXRST | GREG_SWRST_RXRST);   /* no RSTOUT on Apple */
    for (i = 0; i < 1000; i++)
    {
        if (!(gem_rd(u->regs, GREG_SWRST) & (GREG_SWRST_TXRST | GREG_SWRST_RXRST)))
            return TRUE;
        IDOS->Delay(1);
    }
    return FALSE;
}

static void chip_init(struct GMACUnit *u)
{
    const uint8 *e = u->cur_addr;
    uint32 cfg;

    /* DMA */
    gem_wr(u->regs, TXDMA_CFG, TXDMA_CFG_RINGSZ_32 | (0x7ffUL << 10 & TXDMA_CFG_FTHRESH) | TXDMA_CFG_PMODE);
    gem_wr(u->regs, TXDMA_DBHI, 0);
    gem_wr(u->regs, TXDMA_DBLOW, u->txd_phys);
    gem_wr(u->regs, TXDMA_KICK, 0);

    gem_wr(u->regs, RXDMA_CFG, RXDMA_CFG_RINGSZ_64 | ((uint32)RX_OFFSET << 10 & RXDMA_CFG_FBOFF) |
                               ((ETH_HLEN / 2) << 13 & RXDMA_CFG_CSUMOFF) | RXDMA_CFG_FTHRESH_128);
    gem_wr(u->regs, RXDMA_DBHI, 0);
    gem_wr(u->regs, RXDMA_DBLOW, u->rxd_phys);
    gem_wr(u->regs, RXDMA_KICK, RX_RING - 4);
    gem_wr(u->regs, RXDMA_PTHRES, 0);                       /* no PAUSE frames */
    gem_wr(u->regs, RXDMA_BLANK, (5 & RXDMA_BLANK_IPKTS) | (4UL << 12 & RXDMA_BLANK_ITIME));

    /* MAC */
    gem_wr(u->regs, MAC_SNDPAUSE, 0x1bf0);
    gem_wr(u->regs, MAC_IPG0, 0x00);
    gem_wr(u->regs, MAC_IPG1, 0x08);
    gem_wr(u->regs, MAC_IPG2, 0x04);
    gem_wr(u->regs, MAC_STIME, 0x40);
    gem_wr(u->regs, MAC_MINFSZ, 0x40);
    gem_wr(u->regs, MAC_MAXFSZ, 0x20000000 | (ETH_MAXFRAME + 4 + 4));
    gem_wr(u->regs, MAC_PASIZE, 0x07);
    gem_wr(u->regs, MAC_JAMSIZE, 0x04);
    gem_wr(u->regs, MAC_ATTLIM, 0x10);
    gem_wr(u->regs, MAC_MCTYPE, 0x8808);
    gem_wr(u->regs, MAC_RANDSEED, (e[5] | (e[4] << 8)) & 0x3ff);
    gem_wr(u->regs, MAC_ADDR3, 0);
    gem_wr(u->regs, MAC_ADDR4, 0);
    gem_wr(u->regs, MAC_ADDR5, 0);
    gem_wr(u->regs, MAC_ADDR6, 0x0001);
    gem_wr(u->regs, MAC_ADDR7, 0xc200);
    gem_wr(u->regs, MAC_ADDR8, 0x0180);
    gem_wr(u->regs, MAC_AFILT0, 0);
    gem_wr(u->regs, MAC_AFILT1, 0);
    gem_wr(u->regs, MAC_AFILT2, 0);
    gem_wr(u->regs, MAC_AF21MSK, 0);
    gem_wr(u->regs, MAC_AF0MSK, 0);
    gem_wr(u->regs, MAC_NCOLL, 0);
    gem_wr(u->regs, MAC_FASUCC, 0);
    gem_wr(u->regs, MAC_ECOLL, 0);
    gem_wr(u->regs, MAC_LCOLL, 0);
    gem_wr(u->regs, MAC_DTIMER, 0);
    gem_wr(u->regs, MAC_PATMPS, 0);
    gem_wr(u->regs, MAC_RFCTR, 0);
    gem_wr(u->regs, MAC_LERR, 0);
    gem_wr(u->regs, MAC_AERR, 0);
    gem_wr(u->regs, MAC_FCSERR, 0);
    gem_wr(u->regs, MAC_RXCVERR, 0);
    gem_wr(u->regs, MAC_TXCFG, 0);
    gem_wr(u->regs, MAC_RXCFG, 0);
    gem_wr(u->regs, MAC_MCCFG, 0);
    gem_wr(u->regs, MAC_XIFCFG, MAC_XIFCFG_OE);
    gem_wr(u->regs, MAC_TXMASK, MAC_TXSTAT_XMIT);
    gem_wr(u->regs, MAC_RXMASK, MAC_RXSTAT_RCV);
    gem_wr(u->regs, MAC_MCMASK, 0xffffffff);

    /* Bus interface, with Apple's errata bits (as Linux sungem does) */
    cfg = GREG_CFG_RONPAULBIT | GREG_CFG_ENBUG2FIX | (31UL << 1 & GREG_CFG_TXDMALIM) | (31UL << 6 & GREG_CFG_RXDMALIM);
    gem_wr(u->regs, GREG_CFG, cfg);
    if (!(gem_rd(u->regs, GREG_CFG) & GREG_CFG_IBURST))
        gem_wr(u->regs, GREG_CFG, (2UL << 1 & GREG_CFG_TXDMALIM) | (8UL << 6 & GREG_CFG_RXDMALIM));
}

static BOOL phy_init(struct GMACUnit *u)
{
    uint32 cfg = gem_rd(u->regs, MIF_CFG);
    int a;

    cfg &= ~(MIF_CFG_PSELECT | MIF_CFG_POLL | MIF_CFG_BBMODE | MIF_CFG_MDI1);
    gem_wr(u->regs, MIF_CFG, cfg | MIF_CFG_MDI0);
    gem_wr(u->regs, MIF_MASK, 0xffff);           /* no MIF poll interrupts */
    gem_wr(u->regs, PCS_DMODE, PCS_DMODE_MGM);
    gem_wr(u->regs, MAC_XIFCFG, MAC_XIFCFG_OE);

    for (a = 0; a < 32; a++)
    {
        u->phy = a;
        if (mii_read(u, MII_BMCR) != 0xffff) break;
    }
    if (a == 32)
    {
        LOG("no PHY answered on the MII bus\n");
        return FALSE;
    }
    LOG("PHY at %ld, ID %04lx:%04lx\n", (LONG)a, mii_read(u, MII_PHYSID1), mii_read(u, MII_PHYSID2));

    {
        const uint32 adv = ADVERTISE_CSMA | ADVERTISE_10HALF | ADVERTISE_10FULL |
                           ADVERTISE_100HALF | ADVERTISE_100FULL;
        uint32 bmcr = mii_read(u, MII_BMCR), cur = mii_read(u, MII_ADVERTISE);

        /* Open Firmware normally leaves the PHY negotiated (BMCR 1000,
           ADV 01E1 on a Mac Mini): restarting would drop the link for a
           few seconds and slow DHCP down, so only do it when needed. */
        if ((bmcr & BMCR_ANENABLE) && (bmcr & (BMCR_PDOWN | BMCR_ISOLATE)) == 0 &&
            (cur & adv) == adv)
            LOG("PHY already negotiating (BMCR %04lx ADV %04lx), keeping it\n", bmcr, cur);
        else
        {
            LOG("PHY BMCR %04lx ADV %04lx: restarting negotiation\n", bmcr, cur);
            mii_write(u, MII_ADVERTISE, (cur & ~0x1fffUL) | adv);
            mii_write(u, MII_BMCR, BMCR_ANENABLE | BMCR_ANRESTART);
        }
    }
    return TRUE;
}

static void link_check(struct GMACUnit *u)
{
    uint32 bmsr;
    BOOL up;

    (void)mii_read(u, MII_BMSR);              /* link status is latched-low */
    bmsr = mii_read(u, MII_BMSR);
    up = (bmsr != 0xffff) && (bmsr & BMSR_LSTATUS);

    if (up && !u->link_up)
    {
        uint32 common = mii_read(u, MII_ADVERTISE) & mii_read(u, MII_LPA);
        if (common & ADVERTISE_100FULL)      { u->speed = 100; u->full_duplex = TRUE; }
        else if (common & ADVERTISE_100HALF) { u->speed = 100; u->full_duplex = FALSE; }
        else if (common & ADVERTISE_10FULL)  { u->speed = 10;  u->full_duplex = TRUE; }
        else                                 { u->speed = (common & ADVERTISE_10HALF) ? 10 : 100; u->full_duplex = FALSE; }
        /* gigabit PHY (PowerBook5,x "gbit-phy"; BMSR extended status):
           1000BASE-T control (reg 9) bits 9/8 = we advertise full/half,
           1000BASE-T status (reg 10) bits 11/10 = partner full/half. A
           1000 Mbit/s link needs the MAC in GMII mode. */
        if (bmsr & 0x0100)
        {
            uint32 c9 = mii_read(u, 9), s10 = mii_read(u, 10);
            if (c9 != 0xffff && s10 != 0xffff)
            {
                if ((c9 & 0x0200) && (s10 & 0x0800))      { u->speed = 1000; u->full_duplex = TRUE; }
                else if ((c9 & 0x0100) && (s10 & 0x0400)) { u->speed = 1000; u->full_duplex = FALSE; }
            }
        }
        u->link_up = TRUE;
        LOG("link up, %ld Mbit/s %s duplex\n", (LONG)u->speed, u->full_duplex ? (STRPTR)"full" : (STRPTR)"half");
        mac_apply(u);
    }
    else if (!up && u->link_up)
    {
        u->link_up = FALSE;
        LOG("link down\n");
    }
}

static BOOL hw_start(struct GMACUnit *u)
{
    const struct OFDevice *uni_node, *enet;
    const struct OFProperty *prop;
    char buf[128];
    int i;

    if (get_env("GMAC_DEBUG", buf, sizeof(buf)) && buf[0] == '1')
    {
        /* GMAC_LOG puts the log on a real disk, so it survives a freeze */
        if (!get_env("GMAC_LOG", buf, sizeof(buf)) || !(logfh = open_log(buf)))
            logfh = open_log("RAM:gmac.log");
    }
    LOG("%s starting\n", VSTRING);

    /* "_no_network" boot entries load gmac_off.kmod: stay off the hardware */
    if (IExec->FindResident("gmac.off") ||
        (get_env("GMAC_OFF", buf, sizeof(buf)) && buf[0] == '1'))
    {
        LOG("GMAC_OFF set (or gmac.off module present): not starting\n");
        return FALSE;
    }

    if (!(u->port = IExec->CreateMsgPort())) return FALSE;
    if ((u->irq_sig = IExec->AllocSignal(-1)) < 0) return FALSE;

    if (!(u->tport = IExec->CreateMsgPort())) return FALSE;
    if (!(u->treq = (struct TimeRequest *)IExec->CreateIORequest(u->tport, sizeof(struct TimeRequest)))) return FALSE;
    if (IExec->OpenDevice("timer.device", UNIT_MICROHZ, (struct IORequest *)u->treq, 0) != 0) return FALSE;
    u->timer_open = TRUE;

    /* Platform: Open Firmware tree, as macminiide.device does */
    IExec->Forbid();
    IOFT = (struct OFTreeIFace *)IExec->OpenResource("oftree.resource");
    IExec->Permit();
    u->generic = (IOFT == NULL);
    enet = NULL;
    if (u->generic)
        LOG("no oftree.resource: generic PCI mode (no UniNorth clock, PCI interrupt)\n");
    else
    {
        IOFT->Obtain();
        if (!(uni_node = IOFT->FindFirstByName((STRPTR)"uni-n")) || !uni_node->ofd_RegProp)
        { LOG("uni-n node not found\n"); return FALSE; }
        u->uni = (volatile uint32 *)uni_node->ofd_RegProp[0];

        enet = find_enet_node();
        if (!enet) LOG("no ethernet node in OF tree\n");
    }

    /* MAC address: environment, then Open Firmware */
    if (get_env("GMAC_MAC", buf, sizeof(buf)) && parse_mac(buf, u->dev_addr))
        LOG("MAC address from GMAC_MAC\n");
    else if (enet && (((prop = IOFT->FindProperty(enet, (STRPTR)"local-mac-address")) && prop->ofp_Length >= 6) ||
                      ((prop = IOFT->FindProperty(enet, (STRPTR)"mac-address")) && prop->ofp_Length >= 6)))
        memcpy(u->dev_addr, prop->ofp_Prop, 6);

    /* PCI device */
    if (!(ExpBase = IExec->OpenLibrary("expansion.library", 50)) ||
        !(IPCI = (struct PCIIFace *)IExec->GetInterface(ExpBase, "pci", 1, NULL)))
    { LOG("no PCI interface\n"); return FALSE; }
    for (i = 0; gmac_device_ids[i] && !u->pcidev; i++)
        u->pcidev = IPCI->FindDeviceTags(FDT_VendorID, APPLE_VENDOR_ID, FDT_DeviceID, gmac_device_ids[i], TAG_DONE);
    if (!u->pcidev) { LOG("GMAC not found on PCI bus\n"); return FALSE; }
    if (!(u->pci_locked = u->pcidev->Lock(PCI_LOCK_EXCLUSIVE)))
    { LOG("GMAC is in use by another driver\n"); return FALSE; }

    /* Clock on (UniNorth), memory decoding and bus mastering on */
    if (u->uni)
    {
        u->clock_was_on = (u->uni[UNI_N_CLOCK_CNTL / 4] & UNI_N_CLOCK_CNTL_GMAC) != 0;
        u->uni[UNI_N_CLOCK_CNTL / 4] |= UNI_N_CLOCK_CNTL_GMAC;
        (void)u->uni[UNI_N_CLOCK_CNTL / 4];
        IDOS->Delay(1);
    }
    u->pcidev->WriteConfigWord(PCI_COMMAND,
        u->pcidev->ReadConfigWord(PCI_COMMAND) | PCI_COMMAND_MEMORY | PCI_COMMAND_MASTER);
    if (u->generic)
    {
        /* Other machines may map PCI memory elsewhere: ask expansion.library */
        if (!(u->bar = u->pcidev->GetResourceRange(0)))
        { LOG("no resource range for BAR0\n"); return FALSE; }
        u->regs = (volatile uint8 *)u->bar->BaseAddress;
        LOG("BAR0 cpu %08lx, physical %08lx, size %08lx\n",
            u->bar->BaseAddress, u->bar->Physical, u->bar->Size);
    }
    else
        u->regs = (volatile uint8 *)(u->pcidev->ReadConfigLong(PCI_BASE_ADDRESS_0) & PCI_BASE_ADDRESS_MEM_MASK);
    LOG("regs %08lx, clock was %s\n", (ULONG)u->regs, u->clock_was_on ? (STRPTR)"on" : (STRPTR)"off");

    if (!(IMMU = (struct MMUIFace *)IExec->GetInterface((struct Library *)IExec->Data.LibBase, "mmu", 1, NULL)))
    { LOG("no MMU interface\n"); return FALSE; }
    if (addr_is_zero(u->dev_addr) && rom_mac(u->dev_addr))
        LOG("MAC address from the boot ROM\n");
    if (addr_is_zero(u->dev_addr))
    {
        /* right only if Open Firmware used the network (netboot) */
        u->dev_addr[0] = gem_rd(u->regs, MAC_ADDR2) >> 8; u->dev_addr[1] = gem_rd(u->regs, MAC_ADDR2);
        u->dev_addr[2] = gem_rd(u->regs, MAC_ADDR1) >> 8; u->dev_addr[3] = gem_rd(u->regs, MAC_ADDR1);
        u->dev_addr[4] = gem_rd(u->regs, MAC_ADDR0) >> 8; u->dev_addr[5] = gem_rd(u->regs, MAC_ADDR0);
    }
    if (u->generic && (addr_is_zero(u->dev_addr) || (u->dev_addr[0] & 1)))
    {
        /* Emulators may give the chip no address: use a locally administered one */
        static const uint8 fallback[6] = { 0x02, 0x47, 0x4d, 0x41, 0x43, 0x01 };
        memcpy(u->dev_addr, fallback, 6);
        LOG("no MAC address found; using a local one (set GMAC_MAC to change it)\n");
    }
    if (addr_is_zero(u->dev_addr) || (u->dev_addr[0] & 1))
    { LOG("no usable MAC address; set GMAC_MAC\n"); return FALSE; }
    memcpy(u->cur_addr, u->dev_addr, 6);
    LOG("MAC %02lx:%02lx:%02lx:%02lx:%02lx:%02lx\n", (ULONG)u->dev_addr[0], (ULONG)u->dev_addr[1],
        (ULONG)u->dev_addr[2], (ULONG)u->dev_addr[3], (ULONG)u->dev_addr[4], (ULONG)u->dev_addr[5]);

    if (!alloc_dma(u)) { LOG("DMA memory allocation failed\n"); return FALSE; }

    if (!chip_reset(u)) { LOG("chip reset timed out\n"); return FALSE; }
    if (!phy_init(u)) return FALSE;
    init_rings(u);
    chip_init(u);

    /* Interrupt */
    /* expansion.library's mapping first: on the Mac Mini it gives 57
       (OpenPIC 41 + 16), and OF has no interrupts property for the GMAC
       or the ATA controller there. */
    if (get_env("GMAC_IRQ", buf, sizeof(buf)))
        u->irq_num = parse_num(buf);
    else if ((u->irq_num = u->pcidev->MapInterrupt()) == 0 || u->irq_num > 255)
        u->irq_num = pick_irq(enet);
    u->poll_ms = 1000;
    if (get_env("GMAC_POLL", buf, sizeof(buf)) && parse_num(buf) > 0)
        u->poll_ms = parse_num(buf);
    u->irq.is_Node.ln_Type = NT_EXTINTERRUPT;
    u->irq.is_Node.ln_Pri = 5;
    u->irq.is_Node.ln_Name = (STRPTR)"gmac.device";
    u->irq.is_Data = u;
    u->irq.is_Code = (VOID (*)())irq_handler;
    IExec->AddIntServer(u->irq_num, &u->irq);
    u->irq_installed = TRUE;
    LOG("interrupt %ld, tick %ld ms\n", (LONG)u->irq_num, (LONG)u->poll_ms);

    link_check(u);
    return TRUE;
}

static void hw_stop(struct GMACUnit *u)
{
    if (u->regs)
    {
        gem_wr(u->regs, GREG_IMASK, 0xffffffff);
        mac_rxtx_disable(u);
        gem_wr(u->regs, TXDMA_CFG, gem_rd(u->regs, TXDMA_CFG) & ~TXDMA_CFG_ENABLE);
        gem_wr(u->regs, RXDMA_CFG, gem_rd(u->regs, RXDMA_CFG) & ~RXDMA_CFG_ENABLE);
        chip_reset(u);
    }
    if (u->irq_installed) IExec->RemIntServer(u->irq_num, &u->irq);
    u->irq_installed = FALSE;
    u->regs = NULL;
    if (u->pcidev)
    {
        if (u->bar) u->pcidev->FreeResourceRange(u->bar);
        u->bar = NULL;
        if (u->pci_locked) u->pcidev->Unlock();
        IPCI->FreeDevice(u->pcidev);
    }
    u->pcidev = NULL;
    if (u->uni && !u->clock_was_on)
        u->uni[UNI_N_CLOCK_CNTL / 4] &= ~UNI_N_CLOCK_CNTL_GMAC;
    if (u->dma_raw) IExec->FreeVec(u->dma_raw);
    u->dma_raw = NULL;
    if (IMMU) IExec->DropInterface((struct Interface *)IMMU);
    IMMU = NULL;
    if (IPCI) IExec->DropInterface((struct Interface *)IPCI);
    IPCI = NULL;
    if (ExpBase) IExec->CloseLibrary(ExpBase);
    ExpBase = NULL;
    if (IOFT) IOFT->Release();
    IOFT = NULL;
    if (u->timer_open) IExec->CloseDevice((struct IORequest *)u->treq);
    u->timer_open = FALSE;
    if (u->treq) IExec->DeleteIORequest((struct IORequest *)u->treq);
    u->treq = NULL;
    if (u->tport) IExec->DeleteMsgPort(u->tport);
    u->tport = NULL;
    if (u->irq_sig >= 0) IExec->FreeSignal(u->irq_sig);
    u->irq_sig = -1;
    if (u->port) IExec->DeleteMsgPort(u->port);
    u->port = NULL;
    if (logfh) { LOG("stopped\n"); IDOS->Close(logfh); }
    logfh = ZERO;
}

/* ---------------------------------------------------------------------- */
/* Packet I/O                                                             */

static void reply(struct IOSana2Req *req, BYTE err, ULONG wire)
{
    req->ios2_Req.io_Error = err;
    req->ios2_WireError = wire;
    IExec->ReplyMsg(&req->ios2_Req.io_Message);
}

static void fire_event(struct GMACUnit *u, ULONG ev)
{
    struct Opener *o, *onx;
    struct IOSana2Req *r, *rnx;
    FOR_LIST(&u->openers, o, onx)
        FOR_LIST(&o->event_list, r, rnx)
            if (r->ios2_WireError & ev)
            {
                IExec->Remove((struct Node *)r);
                reply(r, 0, ev);
            }
}

static void go_online(struct GMACUnit *u)
{
    if (u->online) return;
    init_rings(u);
    chip_init(u);
    u->online = TRUE;
    mac_apply(u);
    gem_wr(u->regs, TXDMA_CFG, gem_rd(u->regs, TXDMA_CFG) | TXDMA_CFG_ENABLE);
    gem_wr(u->regs, RXDMA_CFG, gem_rd(u->regs, RXDMA_CFG) | RXDMA_CFG_ENABLE);
    gem_wr(u->regs, GREG_IMASK, u->irq_storm ? 0xffffffff : ~GREG_STAT_WANTED);
    gem_wr(u->regs, RXDMA_KICK, RX_RING - 4);
    LOG("online\n");
    fire_event(u, S2EVENT_ONLINE);
}

static void fail_all_io(struct GMACUnit *u, BYTE err, ULONG wire)
{
    struct Opener *o, *onx;
    struct IOSana2Req *r, *rnx;
    FOR_LIST(&u->openers, o, onx)
    {
        FOR_LIST(&o->read_list, r, rnx) { IExec->Remove((struct Node *)r); reply(r, err, wire); }
        FOR_LIST(&o->orphan_list, r, rnx) { IExec->Remove((struct Node *)r); reply(r, err, wire); }
    }
    FOR_LIST(&u->pending_writes, r, rnx) { IExec->Remove((struct Node *)r); reply(r, err, wire); }
}

static void go_offline(struct GMACUnit *u)
{
    if (!u->online) return;
    gem_wr(u->regs, GREG_IMASK, 0xffffffff);
    mac_rxtx_disable(u);
    gem_wr(u->regs, TXDMA_CFG, gem_rd(u->regs, TXDMA_CFG) & ~TXDMA_CFG_ENABLE);
    gem_wr(u->regs, RXDMA_CFG, gem_rd(u->regs, RXDMA_CFG) & ~RXDMA_CFG_ENABLE);
    chip_reset(u);
    u->online = FALSE;
    fail_all_io(u, S2ERR_OUTOFSERVICE, S2WERR_UNIT_OFFLINE);
    LOG("offline\n");
    fire_event(u, S2EVENT_OFFLINE);
}

/* SANA-II buffer management functions are classic 68k functions
   (to in A0, from in A1, length in D0, result in D0) unless the stack is
   native. Calling a 68k function directly as PowerPC code crashes the
   machine, so check and emulate when needed. */
typedef BOOL (*native_copy_fn)(APTR to, APTR from, ULONG n);

/* The AmigaOS 4 way: one hook for all buffer functions, told by the message
   which one is meant. Roadshow's is PowerPC code, so that the emulator is
   out of it. (Its 68k functions are only stubs that jump to native code, but
   each call costs 1.5 us on a 833 MHz G4.) */
typedef ULONG (*native_hook_fn)(struct Hook *hook, APTR object, APTR message);

static void set_hook(struct Opener *o, struct IOSana2Req *r)
{
    struct Sana2Hook *h = r->ios2_Data;
    const Tag *m;

    o->hook = NULL;
    o->hook_rx = o->hook_tx = FALSE;
    if (!h) { reply(r, 0, 0); return; }                 /* back to the functions */
    if (r->ios2_DataLength < sizeof(*h) || !h->s2h_Methods || !h->s2h_Hook.h_Entry)
    { reply(r, S2ERR_BAD_ARGUMENT, S2WERR_GENERIC_ERROR); return; }
    if (!IExec->IsNative((APTR)h->s2h_Hook.h_Entry))    /* no gain: keep the functions */
    { reply(r, S2ERR_NOT_SUPPORTED, S2WERR_GENERIC_ERROR); return; }
    for (m = h->s2h_Methods; *m != TAG_DONE; m++)
    {
        if (*m == S2_CopyToBuff) o->hook_rx = TRUE;
        else if (*m == S2_CopyFromBuff) o->hook_tx = TRUE;
    }
    o->hook = &h->s2h_Hook;
    LOG("native buffer copy hook %08lx (receive %ld, send %ld)\n",
        (ULONG)h->s2h_Hook.h_Entry, (LONG)o->hook_rx, (LONG)o->hook_tx);
    reply(r, 0, 0);
}

static BOOL buf_copy(struct Opener *o, BOOL rx, APTR to, APTR from, ULONG n)
{
    static APTR logged[2];
    APTR fn = rx ? o->rx_copy : o->tx_copy;

    if (o->hook && (rx ? o->hook_rx : o->hook_tx))
    {
        struct SANA2CopyHookMsg m;
        m.schm_Method = rx ? S2_CopyToBuff : S2_CopyFromBuff;
        m.schm_MsgSize = sizeof(m);
        m.schm_To = to;
        m.schm_From = from;
        m.schm_Size = n;
        /* the hook's object is the request's ios2_Data, the packet: the
           hook takes that end of the copy from here, not from the message */
        return ((native_hook_fn)o->hook->h_Entry)(o->hook, rx ? to : from, &m) != 0;
    }
    if (fn != logged[0] && fn != logged[1])
    {
        logged[logged[0] ? 1 : 0] = fn;
        LOG("buffer copy function %08lx is %s\n", (ULONG)fn,
            IExec->IsNative(fn) ? (STRPTR)"native" : (STRPTR)"68k (emulated)");
    }
    if (IExec->IsNative(fn))
        return ((native_copy_fn)fn)(to, from, n) != 0;
    return IExec->EmulateTags(fn,
        ET_RegisterA0, to,
        ET_RegisterA1, from,
        ET_RegisterD0, n,
        TAG_DONE) != 0;
}

static void fill_read(struct Opener *o, struct IOSana2Req *r, uint8 *frame, uint32 len)
{
    uint16 type = (uint16)(frame[12] << 8 | frame[13]);
    BOOL raw = (r->ios2_Req.io_Flags & SANA2IOF_RAW) != 0;
    uint8 *data = raw ? frame : frame + ETH_HLEN;
    uint32 dlen = raw ? len : len - ETH_HLEN;
    BOOL bcast = (frame[0] & frame[1] & frame[2] & frame[3] & frame[4] & frame[5]) == 0xff;

    memset(r->ios2_DstAddr, 0, SANA2_MAX_ADDR_BYTES);
    memset(r->ios2_SrcAddr, 0, SANA2_MAX_ADDR_BYTES);
    memcpy(r->ios2_DstAddr, frame, 6);
    memcpy(r->ios2_SrcAddr, frame + 6, 6);
    r->ios2_PacketType = type;
    r->ios2_DataLength = dlen;
    r->ios2_Req.io_Flags &= ~(SANA2IOF_BCAST | SANA2IOF_MCAST);
    if (bcast) r->ios2_Req.io_Flags |= SANA2IOF_BCAST;
    else if (frame[0] & 1) r->ios2_Req.io_Flags |= SANA2IOF_MCAST;

    if (buf_copy(o, TRUE, r->ios2_Data, data, dlen)) reply(r, 0, 0);
    else reply(r, S2ERR_NO_RESOURCES, S2WERR_BUFF_ERROR);
}

static void deliver(struct GMACUnit *u, uint8 *frame, uint32 len)
{
    uint16 type = (uint16)(frame[12] << 8 | frame[13]);
    struct Opener *o, *onx;
    struct IOSana2Req *r, *rnx;
    BOOL taken = FALSE;

    FOR_LIST(&u->openers, o, onx)
    {
        FOR_LIST(&o->read_list, r, rnx)
        {
            if (r->ios2_PacketType == type || (type <= ETH_MTU && r->ios2_PacketType <= ETH_MTU))
            {
                IExec->Remove((struct Node *)r);
                fill_read(o, r, frame, len);
                taken = TRUE;
                break;
            }
        }
    }
    if (!taken)
    {
        u->stats.UnknownTypesReceived++;
        FOR_LIST(&u->openers, o, onx)
            if (!LIST_EMPTY(&o->orphan_list))
            {
                r = (struct IOSana2Req *)o->orphan_list.mlh_Head;
                IExec->Remove((struct Node *)r);
                fill_read(o, r, frame, len);
                break;
            }
    }
}

static uint32 rx_process(struct GMACUnit *u)
{
    uint32 done = gem_rd(u->regs, RXDMA_DONE), n = 0;

    while (n < RX_RING)
    {
        struct gem_desc *d = &u->rxd[u->rx_new];
        uint32 status, len;

        cache_flush(d, sizeof(*d));
        status = le_ld(&d->ctl_lo);
        if (status & RXDCTRL_OWN) break;
        if (u->rx_new == done)
        {
            /* the chip may still be writing this descriptor */
            done = gem_rd(u->regs, RXDMA_DONE);
            if (u->rx_new == done) break;
        }
        len = (status & RXDCTRL_BUFSZ) >> 16;
        if ((le_ld(&d->ctl_hi) & RXDCTRL_BAD) || len < ETH_HLEN || len > BUF_SIZE - RX_OFFSET)
            u->stats.BadData++;
        else
        {
            uint8 *frame = u->rxbuf[u->rx_new] + RX_OFFSET;
            cache_flush(frame, len);
            u->stats.PacketsReceived++;
            deliver(u, frame, len);
        }
        le_st(&d->ctl_hi, 0);
        le_st(&d->ctl_lo, RXDCTRL_FRESH);
        cache_flush(d, sizeof(*d));
        u->rx_new = (u->rx_new + 1) % RX_RING;
        n++;
    }
    if (n)
    {
        hw_sync();
        /* Four descriptors stay out of the chip's reach. With all of them
           full its done index would equal rx_new, which means "nothing yet"
           above: both sides then waited for each other for ever (seen with
           20000 packets a second). */
        gem_wr(u->regs, RXDMA_KICK, ((u->rx_new & ~3UL) + RX_RING - 4) % RX_RING);
    }
    return n;
}

static uint32 tx_free(struct GMACUnit *u)
{
    return (u->tx_old + TX_RING - u->tx_new - 1) % TX_RING;
}

/* Returns FALSE if the ring is full (request untouched). */
static BOOL tx_send(struct GMACUnit *u, struct IOSana2Req *r)
{
    struct Opener *o = r->ios2_BufferManagement;
    uint32 i = u->tx_new, len;
    uint8 *buf = u->txbuf[i];
    struct gem_desc *d = &u->txd[i];

    if (!tx_free(u)) return FALSE;

    if (r->ios2_Req.io_Flags & SANA2IOF_RAW)
    {
        len = r->ios2_DataLength;
        if (len < ETH_HLEN || len > ETH_MAXFRAME) { reply(r, S2ERR_MTU_EXCEEDED, S2WERR_GENERIC_ERROR); return TRUE; }
        if (!buf_copy(o, FALSE, buf, r->ios2_Data, len)) { reply(r, S2ERR_NO_RESOURCES, S2WERR_BUFF_ERROR); return TRUE; }
    }
    else
    {
        if (r->ios2_DataLength > ETH_MTU) { reply(r, S2ERR_MTU_EXCEEDED, S2WERR_GENERIC_ERROR); return TRUE; }
        memcpy(buf, r->ios2_DstAddr, 6);
        memcpy(buf + 6, u->cur_addr, 6);
        buf[12] = (uint8)(r->ios2_PacketType >> 8);
        buf[13] = (uint8)r->ios2_PacketType;
        len = ETH_HLEN + r->ios2_DataLength;
        if (!buf_copy(o, FALSE, buf + ETH_HLEN, r->ios2_Data, r->ios2_DataLength))
        { reply(r, S2ERR_NO_RESOURCES, S2WERR_BUFF_ERROR); return TRUE; }
    }
    if (len < ETH_MINFRAME) { memset(buf + len, 0, ETH_MINFRAME - len); len = ETH_MINFRAME; }
    cache_flush(buf, len);

    le_st(&d->buf_lo, u->txbuf_phys[i]);
    le_st(&d->buf_hi, 0);
    le_st(&d->ctl_hi, (i % (TX_RING / 2) == 0) ? TXDCTRL_INTME : 0);
    hw_sync();
    le_st(&d->ctl_lo, TXDCTRL_SOF | TXDCTRL_EOF | (len & TXDCTRL_BUFSZ));
    cache_flush(d, sizeof(*d));

    u->tx_new = (i + 1) % TX_RING;
    gem_wr(u->regs, TXDMA_KICK, u->tx_new);
    u->stats.PacketsSent++;
    reply(r, 0, 0);                          /* data is copied; done for the caller */
    return TRUE;
}

static void tx_reclaim(struct GMACUnit *u)
{
    struct IOSana2Req *r;
    u->tx_old = gem_rd(u->regs, TXDMA_TXDONE) % TX_RING;
    while (!LIST_EMPTY(&u->pending_writes))
    {
        r = (struct IOSana2Req *)u->pending_writes.mlh_Head;
        IExec->Remove((struct Node *)r);
        if (!tx_send(u, r))
        {
            IExec->AddHead((struct List *)&u->pending_writes, (struct Node *)r);
            break;
        }
    }
}

/* ---------------------------------------------------------------------- */
/* Commands                                                               */

static const UWORD supported_cmds[] = {
    CMD_READ, CMD_WRITE, CMD_FLUSH, S2_DEVICEQUERY, S2_GETSTATIONADDRESS,
    S2_CONFIGINTERFACE, S2_ADDMULTICASTADDRESS, S2_DELMULTICASTADDRESS,
    S2_MULTICAST, S2_BROADCAST, S2_TRACKTYPE, S2_UNTRACKTYPE, S2_GETTYPESTATS,
    S2_GETSPECIALSTATS, S2_GETGLOBALSTATS, S2_ONEVENT, S2_READORPHAN,
    S2_ONLINE, S2_OFFLINE, S2_ADDMULTICASTADDRESSES, S2_DELMULTICASTADDRESSES,
    S2_SANA2HOOK, NSCMD_DEVICEQUERY, 0
};

static void do_write(struct GMACUnit *u, struct IOSana2Req *r)
{
    if (!u->configured) { reply(r, S2ERR_BAD_STATE, S2WERR_NOT_CONFIGURED); return; }
    if (!u->online) { reply(r, S2ERR_OUTOFSERVICE, S2WERR_UNIT_OFFLINE); return; }
    if (!LIST_EMPTY(&u->pending_writes) || !tx_send(u, r))
        IExec->AddTail((struct List *)&u->pending_writes, (struct Node *)r);
}

static void dispatch(struct GMACUnit *u, struct IOSana2Req *r)
{
    struct Opener *o = r->ios2_BufferManagement;

    switch (r->ios2_Req.io_Command)
    {
    case CMD_READ:
        if (!u->online) { reply(r, S2ERR_OUTOFSERVICE, S2WERR_UNIT_OFFLINE); break; }
        IExec->AddTail((struct List *)&o->read_list, (struct Node *)r);
        break;

    case S2_READORPHAN:
        if (!u->online) { reply(r, S2ERR_OUTOFSERVICE, S2WERR_UNIT_OFFLINE); break; }
        IExec->AddTail((struct List *)&o->orphan_list, (struct Node *)r);
        break;

    case CMD_WRITE:
        do_write(u, r);
        break;

    case S2_BROADCAST:
        memset(r->ios2_DstAddr, 0xff, 6);
        do_write(u, r);
        break;

    case S2_MULTICAST:
        if (!(r->ios2_DstAddr[0] & 1)) { reply(r, S2ERR_BAD_ADDRESS, S2WERR_BAD_MULTICAST); break; }
        do_write(u, r);
        break;

    case S2_DEVICEQUERY:
    {
        struct Sana2DeviceQuery q, *dst = r->ios2_StatData;
        if (!dst) { reply(r, S2ERR_BAD_ARGUMENT, S2WERR_BAD_STATDATA); break; }
        memset(&q, 0, sizeof(q));
        q.SizeAvailable = dst->SizeAvailable;
        q.SizeSupplied = q.SizeAvailable < sizeof(q) ? q.SizeAvailable : sizeof(q);
        q.AddrFieldSize = 48;
        q.MTU = ETH_MTU;
        q.BPS = (u->link_up ? u->speed : 100) * 1000000;
        q.HardwareType = S2WireType_Ethernet;
        q.RawMTU = ETH_MAXFRAME;
        memcpy(dst, &q, q.SizeSupplied);
        reply(r, 0, 0);
        break;
    }

    case S2_GETSTATIONADDRESS:
        memset(r->ios2_SrcAddr, 0, SANA2_MAX_ADDR_BYTES);
        memset(r->ios2_DstAddr, 0, SANA2_MAX_ADDR_BYTES);
        memcpy(r->ios2_SrcAddr, u->cur_addr, 6);
        memcpy(r->ios2_DstAddr, u->dev_addr, 6);
        reply(r, 0, 0);
        break;

    case S2_CONFIGINTERFACE:
        if (u->configured) { reply(r, S2ERR_BAD_STATE, S2WERR_IS_CONFIGURED); break; }
        if (!addr_is_zero(r->ios2_SrcAddr) && !(r->ios2_SrcAddr[0] & 1))
            memcpy(u->cur_addr, r->ios2_SrcAddr, 6);
        u->configured = TRUE;
        u->stats.Reconfigurations++;
        go_online(u);
        reply(r, 0, 0);
        break;

    case S2_ONLINE:
        if (!u->configured) { reply(r, S2ERR_BAD_STATE, S2WERR_NOT_CONFIGURED); break; }
        go_online(u);
        reply(r, 0, 0);
        break;

    case S2_OFFLINE:
        go_offline(u);
        reply(r, 0, 0);
        break;

    case S2_ADDMULTICASTADDRESS:
    case S2_ADDMULTICASTADDRESSES:
        u->mcast_count++;
        if (u->online) mac_apply(u);
        reply(r, 0, 0);
        break;

    case S2_DELMULTICASTADDRESS:
    case S2_DELMULTICASTADDRESSES:
        if (u->mcast_count) u->mcast_count--;
        if (u->online) mac_apply(u);
        reply(r, 0, 0);
        break;

    case S2_ONEVENT:
    {
        ULONG ev = r->ios2_WireError;
        ULONG ok = S2EVENT_ERROR | S2EVENT_TX | S2EVENT_RX | S2EVENT_ONLINE | S2EVENT_OFFLINE |
                   S2EVENT_BUFF | S2EVENT_HARDWARE | S2EVENT_SOFTWARE;
        if (ev & ~ok) { reply(r, S2ERR_NOT_SUPPORTED, S2WERR_BAD_EVENT); break; }
        if ((ev & S2EVENT_ONLINE) && u->online) { reply(r, 0, S2EVENT_ONLINE); break; }
        if ((ev & S2EVENT_OFFLINE) && !u->online) { reply(r, 0, S2EVENT_OFFLINE); break; }
        IExec->AddTail((struct List *)&o->event_list, (struct Node *)r);
        break;
    }

    case S2_GETGLOBALSTATS:
        if (!r->ios2_StatData) { reply(r, S2ERR_BAD_ARGUMENT, S2WERR_BAD_STATDATA); break; }
        memcpy(r->ios2_StatData, &u->stats, sizeof(u->stats));
        reply(r, 0, 0);
        break;

    case S2_GETSPECIALSTATS:
    {
        struct Sana2SpecialStatHeader *h = r->ios2_StatData;
        if (!h) { reply(r, S2ERR_BAD_ARGUMENT, S2WERR_BAD_STATDATA); break; }
        h->RecordCountSupplied = 0;
        reply(r, 0, 0);
        break;
    }

    case S2_TRACKTYPE:
    case S2_UNTRACKTYPE:
        reply(r, 0, 0);
        break;

    case S2_GETTYPESTATS:
        reply(r, S2ERR_BAD_STATE, S2WERR_NOT_TRACKED);
        break;

    case S2_SANA2HOOK:
        set_hook(o, r);
        break;

    case CMD_FLUSH:
    {
        struct Opener *op, *onx;
        struct IOSana2Req *q, *qnx;
        FOR_LIST(&u->openers, op, onx)
        {
            FOR_LIST(&op->read_list, q, qnx) { IExec->Remove((struct Node *)q); reply(q, IOERR_ABORTED, 0); }
            FOR_LIST(&op->orphan_list, q, qnx) { IExec->Remove((struct Node *)q); reply(q, IOERR_ABORTED, 0); }
            FOR_LIST(&op->event_list, q, qnx) { IExec->Remove((struct Node *)q); reply(q, IOERR_ABORTED, 0); }
        }
        reply(r, 0, 0);
        break;
    }

    case NSCMD_DEVICEQUERY:
    {
        /* New-style query uses the IOStdReq layout (io_Data/io_Length),
           which overlaps different fields of IOSana2Req */
        struct IOStdReq *std = (struct IOStdReq *)r;
        struct NSDeviceQueryResult *res = std->io_Data;
        if (!res || std->io_Length < sizeof(*res)) { reply(r, IOERR_BADLENGTH, 0); break; }
        res->DevQueryFormat = 0;
        res->SizeAvailable = sizeof(*res);
        res->DeviceType = NSDEVTYPE_SANA2;
        res->DeviceSubType = 0;
        res->SupportedCommands = (UWORD *)supported_cmds;
        std->io_Actual = sizeof(*res);
        reply(r, 0, 0);
        break;
    }

    default:
        reply(r, IOERR_NOCMD, S2WERR_GENERIC_ERROR);
        break;
    }
}

/* ---------------------------------------------------------------------- */
/* Unit process                                                           */

static void timer_start(struct GMACUnit *u)
{
    u->treq->Request.io_Command = TR_ADDREQUEST;
    u->treq->Time.Seconds = u->poll_ms / 1000;
    u->treq->Time.Microseconds = (u->poll_ms % 1000) * 1000;
    IExec->SendIO((struct IORequest *)u->treq);
    u->timer_busy = TRUE;
}

static void main_loop(struct GMACUnit *u)
{
    ULONG portsig = 1UL << u->port->mp_SigBit, irqsig = 1UL << u->irq_sig;
    ULONG tsig = 1UL << u->tport->mp_SigBit;

    timer_start(u);
    for (;;)
    {
        ULONG got = IExec->Wait(portsig | irqsig | tsig | SIGBREAKF_CTRL_C);
        struct IOSana2Req *r;

        if ((got & SIGBREAKF_CTRL_C) && u->stop) break;

        IExec->ObtainSemaphore(&u->lock);

        if (got & irqsig)
        {
            uint32 st;
            IExec->Disable();
            st = u->irq_status;
            u->irq_status = 0;
            u->irq_burst = 0;
            IExec->Enable();
            if (u->irq_storm && u->poll_ms != 20)
            {
                LOG("interrupt storm on %ld (status %08lx): chip interrupts masked, "
                    "polling every 20 ms\n", (LONG)u->irq_num, st);
                u->poll_ms = 20;
            }
            if (st & GREG_STAT_RXNOBUF) u->stats.Overruns++;
            if (st & GREG_STAT_PCIERR) { LOG("PCI error\n"); fire_event(u, S2EVENT_HARDWARE | S2EVENT_ERROR); }
        }

        while ((r = (struct IOSana2Req *)IExec->GetMsg(u->port)))
            dispatch(u, r);

        if (u->online)
        {
            uint32 n = rx_process(u);
            if (n && !(got & irqsig)) u->rx_without_irq += n;
            tx_reclaim(u);
        }

        if ((got & tsig) && IExec->CheckIO((struct IORequest *)u->treq))
        {
            IExec->WaitIO((struct IORequest *)u->treq);
            u->timer_busy = FALSE;
            u->ms_since_link += u->poll_ms;
            if (u->ms_since_link >= 1000)
            {
                u->ms_since_link = 0;
                link_check(u);
                /* Frames keep turning up with no interrupt: the IRQ number is
                   probably wrong. Fall back to polling. */
                if (u->irq_count == 0 && u->rx_without_irq >= 3 && u->poll_ms > 20)
                {
                    LOG("no interrupts seen on %ld; polling every 20 ms instead\n", (LONG)u->irq_num);
                    u->poll_ms = 20;
                }
            }
            timer_start(u);
        }

        IExec->ReleaseSemaphore(&u->lock);
    }

    if (u->timer_busy)
    {
        IExec->AbortIO((struct IORequest *)u->treq);
        IExec->WaitIO((struct IORequest *)u->treq);
        u->timer_busy = FALSE;
    }
}

static int32 unit_proc(STRPTR args, int32 len, struct ExecBase *sysbase)
{
    struct GMACUnit *u = gunit;
    (void)args; (void)len; (void)sysbase;

    u->irq_sig = -1;
    u->init_ok = hw_start(u);
    if (!u->init_ok)
    {
        hw_stop(u);
        IExec->Forbid();
        IExec->Signal(u->parent, 1UL << u->parent_sig);
        return 0;
    }
    IExec->Signal(u->parent, 1UL << u->parent_sig);

    main_loop(u);

    IExec->ObtainSemaphore(&u->lock);
    go_offline(u);
    IExec->ReleaseSemaphore(&u->lock);
    hw_stop(u);
    IExec->Forbid();
    IExec->Signal(u->parent, 1UL << u->parent_sig);
    return 0;
}

static BOOL unit_start(struct GMACUnit *u)
{
    BOOL ok;

    if (!DOSBase)
    {
        if (!(DOSBase = IExec->OpenLibrary("dos.library", 50))) return FALSE;
        if (!(IDOS = (struct DOSIFace *)IExec->GetInterface(DOSBase, "main", 1, NULL)))
        { IExec->CloseLibrary(DOSBase); DOSBase = NULL; return FALSE; }
    }
    /* fresh state for every session */
    u->configured = u->online = u->link_up = u->full_duplex = FALSE;
    u->speed = 0;
    u->mcast_count = 0;
    u->irq_count = u->irq_status = u->rx_without_irq = 0;
    u->irq_burst = 0;
    u->irq_storm = FALSE;
    u->ms_since_link = 0;
    u->uni = NULL;
    u->bar = NULL;
    u->clock_was_on = FALSE;
    memset(u->dev_addr, 0, 6);
    memset(&u->stats, 0, sizeof(u->stats));

    u->parent = IExec->FindTask(NULL);
    if ((u->parent_sig = IExec->AllocSignal(-1)) < 0) return FALSE;
    IExec->SetSignal(0, 1UL << u->parent_sig);
    u->stop = FALSE;

    u->task = (struct Task *)IDOS->CreateNewProcTags(
        NP_Entry, unit_proc,
        NP_Name, "gmac.device unit 0",
        NP_Priority, 5,
        NP_StackSize, 16384,
        TAG_DONE);
    if (!u->task) { IExec->FreeSignal(u->parent_sig); return FALSE; }

    IExec->Wait(1UL << u->parent_sig);
    ok = u->init_ok;
    IExec->FreeSignal(u->parent_sig);
    if (!ok) u->task = NULL;
    return ok;
}

static void unit_stop(struct GMACUnit *u)
{
    if (!u->task) return;
    u->parent = IExec->FindTask(NULL);
    u->parent_sig = IExec->AllocSignal(-1);
    IExec->SetSignal(0, 1UL << u->parent_sig);
    u->stop = TRUE;
    IExec->Signal(u->task, SIGBREAKF_CTRL_C);
    IExec->Wait(1UL << u->parent_sig);
    IExec->FreeSignal(u->parent_sig);
    u->task = NULL;
}

/* ---------------------------------------------------------------------- */
/* Device interface                                                       */

static uint32 mgr_Obtain(struct DeviceManagerInterface *Self) { return ++Self->Data.RefCount; }
static uint32 mgr_Release(struct DeviceManagerInterface *Self) { return --Self->Data.RefCount; }

static BPTR do_expunge(void)
{
    BPTR seg;
    if (gbase->dev.dd_Library.lib_OpenCnt)
    {
        gbase->dev.dd_Library.lib_Flags |= LIBF_DELEXP;
        return ZERO;
    }
    seg = gbase->seglist;
    IExec->Remove(&gbase->dev.dd_Library.lib_Node);
    if (IDOS) IExec->DropInterface((struct Interface *)IDOS);
    if (DOSBase) IExec->CloseLibrary(DOSBase);
    IDOS = NULL; DOSBase = NULL;
    if (gunit) IExec->FreeVec(gunit);
    gunit = NULL;
    IExec->DeleteLibrary(&gbase->dev.dd_Library);
    return seg;
}

static APTR mgr_Expunge(struct DeviceManagerInterface *Self)
{
    (void)Self;
    return (APTR)do_expunge();
}

static const struct TagItem *next_tag(const struct TagItem **tp)
{
    const struct TagItem *t;
    while ((t = *tp))
    {
        switch (t->ti_Tag)
        {
        case TAG_DONE: *tp = NULL; return NULL;
        case TAG_IGNORE: *tp = t + 1; break;
        case TAG_MORE: *tp = (const struct TagItem *)t->ti_Data; break;
        case TAG_SKIP: *tp = t + 1 + t->ti_Data; break;
        default: *tp = t + 1; return t;
        }
    }
    return NULL;
}

static VOID mgr_Open(struct DeviceManagerInterface *Self, struct IORequest *ior, uint32 unitnum, uint32 flags)
{
    struct IOSana2Req *r = (struct IOSana2Req *)ior;
    struct GMACUnit *u;
    struct Opener *o = NULL;
    const struct TagItem *tags, *t;
    (void)Self;

    gbase->dev.dd_Library.lib_OpenCnt++;     /* hold off expunge meanwhile */
    ior->io_Error = IOERR_OPENFAIL;

    if (unitnum != 0 || ior->io_Message.mn_Length < sizeof(struct IOSana2Req))
        goto fail;

    IExec->ObtainSemaphore(&gbase->lock);
    u = gunit;
    if (u->u.unit_OpenCnt && ((flags & SANA2OPF_MINE) || (u->u.unit_flags & UNITF_ACTIVE)))
    { ior->io_Error = IOERR_UNITBUSY; goto fail_locked; }

    if (!(o = IExec->AllocVec(sizeof(*o), MEMF_PUBLIC | MEMF_CLEAR))) goto fail_locked;
    new_list(&o->read_list);
    new_list(&o->orphan_list);
    new_list(&o->event_list);
    o->prom = (flags & SANA2OPF_PROM) != 0;
    tags = r->ios2_BufferManagement;
    while ((t = next_tag(&tags)))
    {
        if (t->ti_Tag == S2_CopyToBuff) o->rx_copy = (APTR)t->ti_Data;
        else if (t->ti_Tag == S2_CopyFromBuff) o->tx_copy = (APTR)t->ti_Data;
    }
    if (!o->rx_copy || !o->tx_copy) goto fail_locked;

    if (u->u.unit_OpenCnt == 0)
    {
        new_list(&u->openers);
        new_list(&u->pending_writes);
        if (!unit_start(u)) goto fail_locked;
    }

    IExec->ObtainSemaphore(&u->lock);
    IExec->AddTail((struct List *)&u->openers, (struct Node *)o);
    if (o->prom && u->online) mac_apply(u);
    IExec->ReleaseSemaphore(&u->lock);

    if (flags & SANA2OPF_MINE) u->u.unit_flags |= UNITF_ACTIVE;
    u->u.unit_OpenCnt++;
    r->ios2_BufferManagement = o;
    ior->io_Unit = &u->u;
    ior->io_Error = 0;
    gbase->dev.dd_Library.lib_Flags &= ~LIBF_DELEXP;
    IExec->ReleaseSemaphore(&gbase->lock);
    return;

fail_locked:
    IExec->ReleaseSemaphore(&gbase->lock);
fail:
    if (o) IExec->FreeVec(o);
    ior->io_Device = (struct Device *)-1;
    ior->io_Unit = (struct Unit *)-1;
    gbase->dev.dd_Library.lib_OpenCnt--;
}

static APTR mgr_Close(struct DeviceManagerInterface *Self, struct IORequest *ior)
{
    struct IOSana2Req *r = (struct IOSana2Req *)ior;
    struct GMACUnit *u = (struct GMACUnit *)ior->io_Unit;
    struct Opener *o = r->ios2_BufferManagement;
    struct IOSana2Req *q, *qnx;
    (void)Self;

    IExec->ObtainSemaphore(&gbase->lock);
    IExec->ObtainSemaphore(&u->lock);
    FOR_LIST(&o->read_list, q, qnx) { IExec->Remove((struct Node *)q); reply(q, IOERR_ABORTED, 0); }
    FOR_LIST(&o->orphan_list, q, qnx) { IExec->Remove((struct Node *)q); reply(q, IOERR_ABORTED, 0); }
    FOR_LIST(&o->event_list, q, qnx) { IExec->Remove((struct Node *)q); reply(q, IOERR_ABORTED, 0); }
    IExec->Remove((struct Node *)o);
    if (o->prom && u->online) mac_apply(u);
    IExec->ReleaseSemaphore(&u->lock);
    IExec->FreeVec(o);

    if (--u->u.unit_OpenCnt == 0)
    {
        u->u.unit_flags &= ~UNITF_ACTIVE;
        unit_stop(u);
    }
    ior->io_Device = (struct Device *)-1;
    ior->io_Unit = (struct Unit *)-1;
    IExec->ReleaseSemaphore(&gbase->lock);

    if (--gbase->dev.dd_Library.lib_OpenCnt == 0 && (gbase->dev.dd_Library.lib_Flags & LIBF_DELEXP))
        return (APTR)do_expunge();
    return NULL;
}

static VOID mgr_BeginIO(struct DeviceManagerInterface *Self, struct IORequest *ior)
{
    struct GMACUnit *u = (struct GMACUnit *)ior->io_Unit;
    (void)Self;
    ior->io_Message.mn_Node.ln_Type = NT_MESSAGE;
    ior->io_Flags &= ~IOF_QUICK;
    IExec->PutMsg(u->port, &ior->io_Message);
}

static BOOL remove_if_in(struct MinList *l, struct IORequest *ior)
{
    struct MinNode *n, *nx;
    FOR_LIST(l, n, nx)
        if (n == (struct MinNode *)ior)
        {
            IExec->Remove((struct Node *)n);
            return TRUE;
        }
    return FALSE;
}

static VOID mgr_AbortIO(struct DeviceManagerInterface *Self, struct IORequest *ior)
{
    struct GMACUnit *u = (struct GMACUnit *)ior->io_Unit;
    struct Opener *o = ((struct IOSana2Req *)ior)->ios2_BufferManagement;
    BOOL found;
    (void)Self;

    IExec->ObtainSemaphore(&u->lock);
    IExec->Disable();
    found = remove_if_in((struct MinList *)&u->port->mp_MsgList, ior);
    IExec->Enable();
    if (!found) found = remove_if_in(&o->read_list, ior) || remove_if_in(&o->orphan_list, ior) ||
                        remove_if_in(&o->event_list, ior) || remove_if_in(&u->pending_writes, ior);
    if (found) reply((struct IOSana2Req *)ior, IOERR_ABORTED, 0);
    IExec->ReleaseSemaphore(&u->lock);
}

static const APTR mgr_vectors[] = {
    (APTR)mgr_Obtain,
    (APTR)mgr_Release,
    NULL,
    NULL,
    (APTR)mgr_Open,
    (APTR)mgr_Close,
    (APTR)mgr_Expunge,
    NULL,
    (APTR)mgr_BeginIO,
    (APTR)mgr_AbortIO,
    (APTR)-1
};

static const struct TagItem mgr_tags[] = {
    { MIT_Name, (Tag)"__device" },
    { MIT_VectorTable, (Tag)mgr_vectors },
    { MIT_Version, 1 },
    { TAG_DONE, 0 }
};

static const uint32 dev_interfaces[] = { (uint32)mgr_tags, 0 };

static struct Library *dev_init(struct Library *lib, BPTR seglist, struct ExecIFace *iexec)
{
    struct GMACBase *b = (struct GMACBase *)lib;

    IExec = iexec;
    gbase = b;
    b->seglist = seglist;
    lib->lib_Node.ln_Type = NT_DEVICE;
    lib->lib_Node.ln_Pri = 0;
    lib->lib_Node.ln_Name = (STRPTR)DEVNAME;
    lib->lib_Flags = LIBF_SUMUSED | LIBF_CHANGED;
    lib->lib_Version = VERSION;
    lib->lib_Revision = REVISION;
    lib->lib_IdString = (STRPTR)VSTRING;
    IExec->InitSemaphore(&b->lock);

    if (!(gunit = IExec->AllocVec(sizeof(struct GMACUnit), MEMF_PUBLIC | MEMF_CLEAR)))
        return NULL;
    IExec->InitSemaphore(&gunit->lock);
    new_list(&gunit->openers);
    new_list(&gunit->pending_writes);
    b->unit = gunit;
    return lib;
}

static const struct TagItem create_tags[] = {
    { CLT_DataSize, sizeof(struct GMACBase) },
    { CLT_InitFunc, (Tag)dev_init },
    { CLT_Interfaces, (Tag)dev_interfaces },
    { TAG_DONE, 0 }
};

static const char __attribute__((used)) verstag[] = "$VER: " VSTRING;

const struct Resident __attribute__((used)) dev_resident = {
    RTC_MATCHWORD,
    (struct Resident *)&dev_resident,
    (APTR)(&dev_resident + 1),
    RTF_NATIVE | RTF_AUTOINIT,
    VERSION,
    NT_DEVICE,
    0,
    DEVNAME,
    VSTRING,
    (APTR)create_tags
};
