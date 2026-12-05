/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright (C) 2026 Adam Polkosnik */
#ifndef GMAC_HW_H
#define GMAC_HW_H
/*
 * Apple GMAC (Sun GEM) register map and low-level helpers.
 *
 * Register offsets and bit meanings follow the Sun GEM programming model as
 * used by the Linux "sungem" driver (drivers/net/ethernet/sun/sungem.h).
 * All GEM registers and DMA descriptors are little-endian.
 */

#include <exec/types.h>

/* PCI IDs of Apple's GMAC cells (vendor 0x106b) */
#define APPLE_VENDOR_ID         0x106b
static const UWORD gmac_device_ids[] = {
    0x0021, /* UniNorth GMAC */
    0x0024, /* UniNorth/Pangea GMAC */
    0x0032, /* UniNorth 2 GMAC (Mac Mini G4, PowerBook/iBook G4) */
    0x004c, /* K2 GMAC */
    0x0051, /* Shasta GMAC */
    0
};

/* UniNorth host bridge ("uni-n" node), big-endian registers */
#define UNI_N_CLOCK_CNTL        0x20
#define UNI_N_CLOCK_CNTL_GMAC   0x00000002
#define UNI_N_CLOCK_CNTL_ATA100 0x00000010   /* what macminiide.device sets */

/* Global registers */
#define GREG_SEBSTATE   0x0000
#define GREG_CFG        0x0004
#define GREG_STAT       0x000C
#define GREG_IMASK      0x0010
#define GREG_IACK       0x0014
#define GREG_STAT2      0x001C
#define GREG_PCIESTAT   0x1000
#define GREG_PCIEMASK   0x1004
#define GREG_BIFCFG     0x1008
#define GREG_BIFDIAG    0x100C
#define GREG_SWRST      0x1010

#define GREG_CFG_IBURST      0x00000001
#define GREG_CFG_TXDMALIM    0x0000003e
#define GREG_CFG_RXDMALIM    0x000007c0
#define GREG_CFG_RONPAULBIT  0x00000800   /* Apple-only */
#define GREG_CFG_ENBUG2FIX   0x00001000   /* Apple-only */

#define GREG_STAT_TXINTME    0x00000001
#define GREG_STAT_TXALL      0x00000002
#define GREG_STAT_TXDONE     0x00000004
#define GREG_STAT_RXDONE     0x00000010
#define GREG_STAT_RXNOBUF    0x00000020
#define GREG_STAT_RXTAGERR   0x00000040
#define GREG_STAT_PCS        0x00002000
#define GREG_STAT_TXMAC      0x00004000
#define GREG_STAT_RXMAC      0x00008000
#define GREG_STAT_MAC        0x00010000
#define GREG_STAT_MIF        0x00020000
#define GREG_STAT_PCIERR     0x00040000
#define GREG_STAT_ABNORMAL   (GREG_STAT_RXNOBUF | GREG_STAT_RXTAGERR | GREG_STAT_PCS | \
                              GREG_STAT_TXMAC | GREG_STAT_RXMAC | GREG_STAT_MAC | \
                              GREG_STAT_MIF | GREG_STAT_PCIERR)
/* Interrupts the driver enables. PCS and MIF are left masked: the Mac Mini
   uses an MII PHY (PCS unused) and the MIF is not polled. A PCS interrupt
   that is never acknowledged through PCS_ISTAT keeps the line asserted. */
#define GREG_STAT_WANTED     (GREG_STAT_TXALL | GREG_STAT_TXINTME | GREG_STAT_RXDONE | \
                              GREG_STAT_RXNOBUF | GREG_STAT_RXTAGERR | GREG_STAT_TXMAC | \
                              GREG_STAT_RXMAC | GREG_STAT_MAC | GREG_STAT_PCIERR)

#define GREG_SWRST_TXRST     0x00000001
#define GREG_SWRST_RXRST     0x00000002
#define GREG_SWRST_RSTOUT    0x00000004   /* not used on Apple cells */

/* TX DMA */
#define TXDMA_KICK      0x2000
#define TXDMA_CFG       0x2004
#define TXDMA_DBLOW     0x2008
#define TXDMA_DBHI      0x200C
#define TXDMA_TXDONE    0x2100
#define TXDMA_FSZ       0x2118

#define TXDMA_CFG_ENABLE     0x00000001
#define TXDMA_CFG_RINGSZ_32  0x00000000
#define TXDMA_CFG_RINGSZ_64  0x00000002
#define TXDMA_CFG_RINGSZ_128 0x00000004
#define TXDMA_CFG_FTHRESH    0x001ffc00
#define TXDMA_CFG_PMODE      0x00200000

/* RX DMA */
#define RXDMA_CFG       0x4000
#define RXDMA_DBLOW     0x4004
#define RXDMA_DBHI      0x4008
#define RXDMA_PTHRES    0x4020
#define RXDMA_KICK      0x4100
#define RXDMA_DONE      0x4104
#define RXDMA_BLANK     0x4108
#define RXDMA_FSZ       0x4120

#define RXDMA_CFG_ENABLE     0x00000001
#define RXDMA_CFG_RINGSZ_32  0x00000000
#define RXDMA_CFG_RINGSZ_64  0x00000002
#define RXDMA_CFG_RINGSZ_128 0x00000004
#define RXDMA_CFG_FBOFF      0x00001c00   /* first byte offset, << 10 */
#define RXDMA_CFG_CSUMOFF    0x000fe000   /* checksum start / 2, << 13 */
#define RXDMA_CFG_FTHRESH_128 0x02000000

#define RXDMA_BLANK_IPKTS    0x000001ff
#define RXDMA_BLANK_ITIME    0x000ff000

/* MAC */
#define MAC_TXRST       0x6000
#define MAC_RXRST       0x6004
#define MAC_SNDPAUSE    0x6008
#define MAC_TXSTAT      0x6010
#define MAC_RXSTAT      0x6014
#define MAC_CSTAT       0x6018
#define MAC_TXMASK      0x6020
#define MAC_RXMASK      0x6024
#define MAC_MCMASK      0x6028
#define MAC_TXCFG       0x6030
#define MAC_RXCFG       0x6034
#define MAC_MCCFG       0x6038
#define MAC_XIFCFG      0x603C
#define MAC_IPG0        0x6040
#define MAC_IPG1        0x6044
#define MAC_IPG2        0x6048
#define MAC_STIME       0x604C
#define MAC_MINFSZ      0x6050
#define MAC_MAXFSZ      0x6054
#define MAC_PASIZE      0x6058
#define MAC_JAMSIZE     0x605C
#define MAC_ATTLIM      0x6060
#define MAC_MCTYPE      0x6064
#define MAC_ADDR0       0x6080   /* (addr[4] << 8) | addr[5] */
#define MAC_ADDR1       0x6084   /* (addr[2] << 8) | addr[3] */
#define MAC_ADDR2       0x6088   /* (addr[0] << 8) | addr[1] */
#define MAC_ADDR3       0x608C
#define MAC_ADDR4       0x6090
#define MAC_ADDR5       0x6094
#define MAC_ADDR6       0x6098
#define MAC_ADDR7       0x609C
#define MAC_ADDR8       0x60A0
#define MAC_AFILT0      0x60A4
#define MAC_AFILT1      0x60A8
#define MAC_AFILT2      0x60AC
#define MAC_AF21MSK     0x60B0
#define MAC_AF0MSK      0x60B4
#define MAC_HASH0       0x60C0   /* 16 registers, 0x60C0..0x60FC */
#define MAC_NCOLL       0x6100
#define MAC_FASUCC      0x6104
#define MAC_ECOLL       0x6108
#define MAC_LCOLL       0x610C
#define MAC_DTIMER      0x6110
#define MAC_PATMPS      0x6114
#define MAC_RFCTR       0x6118
#define MAC_LERR        0x611C
#define MAC_AERR        0x6120
#define MAC_FCSERR      0x6124
#define MAC_RXCVERR     0x6128
#define MAC_RANDSEED    0x6130

#define MAC_TXCFG_ENAB  0x00000001
#define MAC_TXCFG_ICS   0x00000002   /* ignore carrier sense (full duplex) */
#define MAC_TXCFG_ICOLL 0x00000004   /* ignore collisions (full duplex) */

#define MAC_RXCFG_ENAB  0x00000001
#define MAC_RXCFG_SPAD  0x00000002
#define MAC_RXCFG_SFCS  0x00000004
#define MAC_RXCFG_PROM  0x00000008
#define MAC_RXCFG_PGRP  0x00000010
#define MAC_RXCFG_HFE   0x00000020

#define MAC_XIFCFG_OE   0x00000001
#define MAC_XIFCFG_LBCK 0x00000002
#define MAC_XIFCFG_DISE 0x00000004   /* disable echo (half duplex) */
#define MAC_XIFCFG_GMII 0x00000008

#define MAC_TXSTAT_XMIT 0x00000001
#define MAC_RXSTAT_RCV  0x00000001

/* MIF (MII management) */
#define MIF_BBCLK       0x6200
#define MIF_BBDATA      0x6204
#define MIF_BBOENAB     0x6208
#define MIF_FRAME       0x620C
#define MIF_CFG         0x6210
#define MIF_MASK        0x6214
#define MIF_STATUS      0x6218
#define MIF_SMACHINE    0x621C

#define MIF_CFG_PSELECT 0x00000001
#define MIF_CFG_POLL    0x00000002
#define MIF_CFG_BBMODE  0x00000004
#define MIF_CFG_MDI0    0x00000100
#define MIF_CFG_MDI1    0x00000200

#define MIF_FRAME_ST    0x40000000   /* start bits "01" */
#define MIF_FRAME_OP_RD 0x20000000
#define MIF_FRAME_OP_WR 0x10000000
#define MIF_FRAME_PHYAD 0x0f800000
#define MIF_FRAME_REGAD 0x007c0000
#define MIF_FRAME_TAMSB 0x00020000
#define MIF_FRAME_TALSB 0x00010000
#define MIF_FRAME_DATA  0x0000ffff

/* PCS */
#define PCS_MIISTAT     0x9004
#define PCS_ISTAT       0x9018   /* PCS interrupt status, read clears */
#define PCS_DMODE       0x9050
#define PCS_DMODE_MGM   0x00000004   /* MII/GMII mode, PCS unused */

/* MII registers (IEEE 802.3 clause 22) */
#define MII_BMCR        0
#define MII_BMSR        1
#define MII_PHYSID1     2
#define MII_PHYSID2     3
#define MII_ADVERTISE   4
#define MII_LPA         5

#define BMCR_RESET      0x8000
#define BMCR_ANENABLE   0x1000
#define BMCR_ANRESTART  0x0200
#define BMCR_PDOWN      0x0800
#define BMCR_ISOLATE    0x0400
#define BMSR_LSTATUS    0x0004
#define BMSR_ANEGCOMPLETE 0x0020
#define ADVERTISE_CSMA  0x0001
#define ADVERTISE_10HALF  0x0020
#define ADVERTISE_10FULL  0x0040
#define ADVERTISE_100HALF 0x0080
#define ADVERTISE_100FULL 0x0100

/* DMA descriptors: two little-endian 64-bit words each */
struct gem_desc
{
    volatile uint32 ctl_lo;   /* control/status bits 0..31  */
    volatile uint32 ctl_hi;   /* control/status bits 32..63 */
    volatile uint32 buf_lo;   /* buffer DMA address bits 0..31 */
    volatile uint32 buf_hi;   /* buffer DMA address bits 32..63 */
};

#define TXDCTRL_BUFSZ   0x00007fff   /* in ctl_lo */
#define TXDCTRL_EOF     0x40000000   /* in ctl_lo */
#define TXDCTRL_SOF     0x80000000   /* in ctl_lo */
#define TXDCTRL_INTME   0x00000001   /* in ctl_hi (bit 32) */

#define RXDCTRL_BUFSZ   0x7fff0000   /* in ctl_lo, received length */
#define RXDCTRL_OWN     0x80000000   /* in ctl_lo, set = owned by the chip */
#define RXDCTRL_BAD     0x40000000   /* in ctl_hi (bit 62) */

/* Little-endian MMIO and memory access */
static inline uint32 gem_rd(volatile uint8 *base, uint32 off)
{
    uint32 v;
    __asm__ volatile ("lwbrx %0,%1,%2; eieio" : "=r" (v) : "b" (base), "r" (off) : "memory");
    return v;
}

static inline void gem_wr(volatile uint8 *base, uint32 off, uint32 v)
{
    __asm__ volatile ("stwbrx %0,%1,%2; eieio" : : "r" (v), "b" (base), "r" (off) : "memory");
}

static inline uint32 le_ld(volatile uint32 *p)
{
    uint32 v;
    __asm__ volatile ("lwbrx %0,0,%1" : "=r" (v) : "r" (p) : "memory");
    return v;
}

static inline void le_st(volatile uint32 *p, uint32 v)
{
    __asm__ volatile ("stwbrx %0,0,%1" : : "r" (v), "r" (p) : "memory");
}

static inline void hw_sync(void)
{
    __asm__ volatile ("sync" : : : "memory");
}

/* Write back (and drop) data cache lines covering [p, p+len) */
static inline void cache_flush(const void *p, uint32 len)
{
    uint32 a = (uint32)p & ~31UL, end = (uint32)p + len;
    for (; a < end; a += 32)
        __asm__ volatile ("dcbf 0,%0" : : "r" (a) : "memory");
    __asm__ volatile ("sync" : : : "memory");
}

#endif /* GMAC_HW_H */
