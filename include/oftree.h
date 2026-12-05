/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright (C) 2026 Adam Polkosnik */
#ifndef GMAC_OFTREE_H
#define GMAC_OFTREE_H
/*
 * oftree.resource interface of the AmigaOS 4.0 Mac Mini kernel (52.x).
 *
 * The resource is private and has no SDK header. These declarations were
 * rebuilt from the DWARF debug information shipped inside the 4.0 Mac Mini
 * modules dbdma.library and macminiide.device.kmod (struct layout and member
 * offsets are taken verbatim from there). Usage pattern, taken from
 * macminiide.device.kmod:
 *
 *   struct OFTreeIFace *ofi = IExec->OpenResource("oftree.resource");
 *   ofi->Obtain();
 *   node = ofi->FindFirstByName("uni-n");
 *   ...
 *   ofi->Release();
 *
 * i.e. OpenResource() returns the interface itself, not a library base.
 * As with other OS4 interfaces, the methods take Self implicitly (APICALL);
 * do not pass ofi again.
 */

#include <exec/types.h>
#include <exec/nodes.h>
#include <exec/lists.h>
#include <exec/interfaces.h>
#include <utility/hooks.h>

typedef void *phandle;

enum OFDevType
{
    OFDT_BOOTROM         = 0,
    OFDT_PCIBUS          = 1,
    OFDT_ATA6_CONTROLLER = 2,
    OFDT_ATA3_CONTROLLER = 3,
    OFDT_FIREWIRE        = 4,
    OFDT_HDD_LIKE        = 5,
    OFDT_CDROM_LIKE      = 6,
    OFDT_ENET_NETWORK    = 7,
    OFDT_ENET_PHYSICAL   = 8,
    OFDT_CPU             = 9,
    OFDT_NVRAM           = 10,
    OFDT_SERIAL          = 11,
    OFDT_DISPLAY         = 12,
    OFDT_USB             = 13,
    OFDT_EHCI            = 14,
    OFDT_MACIO           = 15,
    OFDT_OPENPIC         = 16,
    OFDT_GPIO            = 17,
    OFDT_OTHER           = 18
};

struct OPICInterr                       /* size 4 */
{
    UWORD opi_IRQLevel;
    UWORD opi_Sense;
};

struct OFProperty                       /* size 16 */
{
    STRPTR ofp_Name;
    UBYTE *ofp_Prop;
    ULONG  ofp_Length;
    ULONG  ofp_Pad;
};

struct OFDevice                         /* size 104 */
{
    struct MinNode     ofd_ExecNode;              /* +0x00 */
    struct OFDevice   *ofd_Parent;                /* +0x08 */
    struct MinList     ofd_Childs;                /* +0x0c */
    STRPTR             ofd_ShortName;             /* +0x18 */
    STRPTR             ofd_FullName;              /* +0x1c */
    enum OFDevType     ofd_Type;                  /* +0x20 */
    STRPTR             ofd_Name;                  /* +0x24 */
    STRPTR             ofd_DevType;               /* +0x28 */
    phandle            ofd_OFHandle;              /* +0x2c */
    ULONG              ofd_NumProperties;         /* +0x30 */
    struct OFProperty *ofd_Properties;            /* +0x34 */
    ULONG              ofd_RegPropLen;            /* +0x38 */
    ULONG             *ofd_RegProp;               /* +0x3c */
    UBYTE              ofd_PSizeCells;            /* +0x40 */
    UBYTE              ofd_PAddressCells;         /* +0x41 */
    UBYTE              ofd_PInterruptCells;       /* +0x42 */
    UBYTE              ofd_spare1;                /* +0x43 */
    ULONG              ofd_NumInterrupts;         /* +0x44 */
    struct OPICInterr *ofd_Interrupts;            /* +0x48 */
    struct OFDevice   *ofd_InterrParent;          /* +0x4c */
    ULONG              ofd_RangesPropLen;         /* +0x50 */
    ULONG             *ofd_RangesProp;            /* +0x54 */
    ULONG              ofd_AssignedAddressesLen;  /* +0x58 */
    ULONG             *ofd_AssignedAddressesProp; /* +0x5c */
    UWORD              ofd_InPCIBus;              /* +0x60 */
    UWORD              ofd_Pad1;                  /* +0x62 */
    LONG               ofd_Bus2ExpansionOffset;   /* +0x64 */
};

struct OFTreeIFace                      /* size 132 */
{
    struct InterfaceData Data;
    uint32 APICALL (*Obtain)(struct OFTreeIFace *Self);
    uint32 APICALL (*Release)(struct OFTreeIFace *Self);
    void APICALL (*Expunge)(struct OFTreeIFace *Self);
    struct Interface * APICALL (*Clone)(struct OFTreeIFace *Self);
    const struct OFDevice * APICALL (*FindFirstByTag)(struct OFTreeIFace *Self, enum OFDevType type);
    const struct OFDevice * APICALL (*FindFirstByName)(struct OFTreeIFace *Self, const STRPTR name);
    const struct OFDevice * APICALL (*FindNextByTag)(struct OFTreeIFace *Self, const struct OFDevice *prev, enum OFDevType type);
    const struct OFDevice * APICALL (*FindNextByName)(struct OFTreeIFace *Self, const struct OFDevice *prev, const STRPTR name);
    void APICALL (*LinearWalk)(struct OFTreeIFace *Self, const struct Hook *hook);
    void APICALL (*HierarchicalWalk)(struct OFTreeIFace *Self, const struct Hook *hook);
    struct MinList * APICALL (*Duplicate)(struct OFTreeIFace *Self, const APTR what);
    const struct OFDevice * APICALL (*FindByPCIID)(struct OFTreeIFace *Self, const uint8 bus, const uint8 dev, const uint8 fn);
    const struct OFDevice * APICALL (*FindNextByPCIID)(struct OFTreeIFace *Self, const struct OFDevice *prev, const uint8 bus, const uint8 dev, const uint8 fn);
    const struct OFDevice * APICALL (*FindChildByPCIID)(struct OFTreeIFace *Self, const struct OFDevice *parent, const uint8 bus, const uint8 dev, const uint8 fn);
    const struct OFDevice * APICALL (*FindParentByTag)(struct OFTreeIFace *Self, const struct OFDevice *child, enum OFDevType type);
    const struct OFDevice * APICALL (*FindParentByName)(struct OFTreeIFace *Self, const struct OFDevice *child, const STRPTR name);
    const struct OFProperty * APICALL (*FindProperty)(struct OFTreeIFace *Self, const struct OFDevice *dev, const STRPTR name);
    uint64 APICALL (*ComputePCIInterrupt)(struct OFTreeIFace *Self, const struct OFDevice *dev);
};

#endif /* GMAC_OFTREE_H */
