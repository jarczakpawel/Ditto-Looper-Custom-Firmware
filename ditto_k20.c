#include "ditto_custom.c"

#define REG8(a) (*(volatile uint8_t *)(uintptr_t)(a))
#define REG16(a) (*(volatile uint16_t *)(uintptr_t)(a))
#define REG32(a) (*(volatile uint32_t *)(uintptr_t)(a))
#define USB(o) REG8(0x40072000u + (o))
#define SAI(o) REG32(0x4002f000u + (o))
#define MCG(o) REG8(0x40064000u + (o))
#define SIM(o) REG32(0x40048000u + (o))
#define GPIO(p,o) REG32(0x400ff000u + 64u * (p) + (o))
#define PCR(p,n) REG32(0x40049000u + 4096u * (p) + 4u * (n))
#define RAMCODE __attribute__((section(".ramcode")))


enum { SAMPLE_RATE = 46875, BUS_KHZ = 60000, PRESS_FRAMES = 94 };
static Looper looper;
__attribute__((section(".pcm"),aligned(32))) static PagedLoop pages;
_Static_assert(offsetof(PagedLoop,dma) + sizeof pages.dma <= 4096, "PCM DMA span");
static Diagnostics diagnostics;
static LevelControl knob;
static uint32_t supply_sum, supply_at, supply_count, supply_tick;
static uint16_t supply_history[64], supply;
static _Atomic uint32_t gain, ui_status, simulated_switch, test_path;
static volatile uint32_t fault_code, audio_errors, max_cycles, audio_overruns;
static uint32_t relay_since;
static int relay_mode;
static bool relay_pulsing, gpio_ready, power_good;
static _Atomic uint32_t reported_length, reported_clips, reported_rejections;
static _Atomic bool storage_fault, recovering, reset_loops_request;
static _Atomic unsigned restart_request;
static uint32_t bootloader_key, bootloader_armed_at, bootloader_requested_at;


extern uint32_t _stack, _vectors[], _vectors_end[], _vectors_image[];
extern uint32_t _data[], _data_end[], _data_image[], _bss[], _bss_end[];

typedef uint32_t AliasWord __attribute__((may_alias));

void __aeabi_memset(void *dst, size_t bytes, int value)
{
    volatile uint8_t *p = dst;
    while (bytes && ((uintptr_t)p & 3u)) {
        *p++ = (uint8_t)value;
        --bytes;
    }
    uint32_t word = (uint8_t)value * 0x01010101u;
    while (bytes >= 4u) {
        *(volatile AliasWord *)p = word;
        p += 4;
        bytes -= 4;
    }
    while (bytes--) *p++ = (uint8_t)value;
}

void __aeabi_memset4(void *, size_t, int) __attribute__((alias("__aeabi_memset")));
void __aeabi_memset8(void *, size_t, int) __attribute__((alias("__aeabi_memset")));

void __aeabi_memclr4(void *dst, size_t bytes)
{
    __aeabi_memset(dst,bytes,0);
}

void __aeabi_memclr(void *, size_t) __attribute__((alias("__aeabi_memclr4")));
void __aeabi_memclr8(void *, size_t) __attribute__((alias("__aeabi_memclr4")));

void __aeabi_memcpy(void *,const void *,size_t) __attribute__((alias("__aeabi_memcpy4")));
void __aeabi_memcpy8(void *,const void *,size_t) __attribute__((alias("__aeabi_memcpy4")));
void __aeabi_memcpy4(void *dst, const void *src, size_t bytes)
{
    volatile uint8_t *p = dst;
    const uint8_t *q = src;
    if (!(((uintptr_t)p | (uintptr_t)q) & 3u)) {
        while (bytes >= 4u) {
            *(volatile AliasWord *)p = *(const AliasWord *)q;
            p += 4;
            q += 4;
            bytes -= 4;
        }
    }
    while (bytes--) *p++ = *q++;
}

__attribute__((naked,section(".entry"))) void ditto_entry(void)
{
    __asm volatile("cpsid i\nldr r0, =_stack\nmsr msp, r0\nmovs r0, #0\n"
                   "msr control, r0\nmsr basepri, r0\nisb\nb ditto_start");
}

static void trap(void)
{
    __asm volatile("cpsid i");
    if (gpio_ready) {
        GPIO(2,4) = 1u;
        GPIO(1,8) = (1u << 18) | (1u << 23);
    }
    fault_code = REG32(0xe000ed04) & 511u;
    for (;;) __asm volatile("nop");
}

static void audio_irq(void);
static void usb_irq(void);
typedef void (*Vector)(void);
__attribute__((section(".vectors"),used))
static const Vector vectors[256] = {
    [0] = (Vector)&_stack, [1] = ditto_entry, [2 ... 50] = trap,
    [51] = audio_irq, [52 ... 88] = trap, [89] = usb_irq, [90 ... 255] = trap
};

static bool wait_mcg(uint8_t mask, uint8_t state)
{
    for (unsigned i = 0; i < 100000u; ++i)
        if ((MCG(6) & mask) == state) return true;
    return false;
}

static bool clocks_init(void)
{
    REG32(0x4000d000) = 0;
    SIM(0x38) |= 0x7e00u;
    SIM(0x44) = 0x01150000;
    if ((MCG(6) & 0x6c) != 0x6c) {
        MCG(1) = (MCG(1) & 0xc3u) | 0x1cu;
        MCG(0) = 0xa0;
        if (!wait_mcg(0x1e, 0x0a)) return false;
        MCG(5) |= 0x20;
        MCG(0x10) &= ~0x10u;
        MCG(4) &= 0x78;
        MCG(5) = 0x64;
        if (!wait_mcg(0x60, 0x60)) return false;
        MCG(0) &= 0x3f;
        if (!wait_mcg(0x0c, 0x0c)) return false;
    }
    if ((MCG(4) & 0x87) || (MCG(5) & 31) != 4) return false;
    SIM(4) |= 0x51000u;
    SIM(0x48) = 9;
    SIM(0x34) |= 1u << 18;
    SIM(0x3c) |= 0x808000u;
    SIM(0x30) |= 1u << 27;
    REG32(0x40037000) = 1;
    REG32(0x40037100) = UINT32_MAX;
    REG32(0x40037108) = 1;
    return true;
}

static uint32_t ticks(void)
{
    return ~REG32(0x40037104);
}

#define NFC(o) REG32(0x400abf00u + (o))

typedef struct {
    const NandProfile *profile;
    PageAdapter *adapter;
    const NandEvidence *(*read_evidence)(const NandProfile *);
    PageRegion pool;
    const uint32_t *allowed_pcm;
    ProbeStatus (*claim_blank_block)(uint32_t);
    ProbeStatus (*warm_claim)(uint32_t);
    bool (*warm_busy)(void);
    const BlockRecycler *recycler;
    bool (*reserve_blank_row)(uint32_t);
    bool (*quarantine)(uint32_t);
    const uint32_t *quarantined;
    uint32_t timeout_ticks, erase_timeout_ticks;
    bool commissioned;
    uint16_t *erase_counts, *program_counts;
    unsigned program_count_blocks;
    uint16_t ecc_offset;
    uint8_t status_byte, correction_limit;
} MediaLayout;

static const MediaLayout *board_media(const uint8_t id[5]);
static MediaLayout probed_layout;

static const MediaLayout *layout;
static uint8_t detected_nand_id[8], detected_nand_gpio_id[8];
static bool nand_id_present, nand_gpio_id_valid;
static Journal journal;
static const SavedLoop *settings;
static struct {
    uint32_t row;
    bool write;
    uint32_t corrected, uncorrectable;
    uint32_t pcm_programs, pcm_programs_done, erase_commands, erase_done, pcm_reads, raw_reads;
    union {
        struct {
            uint8_t onfi[3*256];
            uint32_t allowed[BLOCK_WORDS];
        } probe;
        _Alignas(32) int32_t native[2*PAGE_WORDS];
        uint16_t upper_program_counts[NAND_BLOCKS];
        uint16_t erase_counts[NAND_BLOCKS];
    };
    uint16_t factory_entries[PAGE_WORDS-1];
} nand;
static uint16_t program_counts[NAND_BLOCKS];
static bool factory_valid, write_enabled;
static BlockRecycler recycle;

static bool media_owned(unsigned b)
{
    return b && b < pages.blocks && b != pages.blocks/2u && marked(pages.permitted,b);
}

static bool media_writable(unsigned b)
{
    return write_enabled && power_good && !storage_fault && !recovering &&
        !marked(pages.quarantined,b);
}

static bool recycle_start(uint32_t b)
{
    return media_owned(b) && media_writable(b) && layout->recycler->start(b);
}

static void nfc_launch(uint32_t row, void *data, bool write)
{
    if (write)
        for (unsigned i=0; i<64u/4u; ++i)
            REG32(0x400a8800u + 4u*i) = UINT32_MAX;
    NFC(0x38) |= 0xe0000;
    NFC(0x30) = (NFC(0x30) & ~15u) | 0xe0001u;
    NFC(0x0c) = 0x11000000u | row;
    NFC(8) = 0;
    NFC(0x20) = (uint32_t)(uintptr_t)data;
    NFC(0x24) = 0x80000002u;
    NFC(4) = write ? 0x80ffda00u : 0x007efa00u;
    NFC(0) = write ? 0x10700000u : 0x30700000u;
    __asm volatile("dmb" ::: "memory");
    NFC(4) |= 1;
}

static uint16_t *program_counter(unsigned b)
{
    if (layout->program_counts)
        return b < layout->program_count_blocks ? &layout->program_counts[b] : NULL;
    if (b < NAND_BLOCKS) return &program_counts[b];
    if (layout == &probed_layout && !layout->adapter && b < MAX_BLOCKS)
        return &nand.upper_program_counts[b-NAND_BLOCKS];
    return NULL;
}

static bool nfc_start(void *context, uint32_t row, int32_t *pcm, bool write)
{
    (void)context;
    unsigned b = row/NAND_BLOCK_PAGES;
    if (!layout || !pcm) return false;
    uintptr_t address = (uintptr_t)pcm;
    unsigned bytes = layout->adapter ? 4096u : 2048u;
    if ((address & (layout->adapter ? 3u : 7u)) ||
        address < 0x1fff0000u || address > 0x20010000u-bytes ||
        (address < 0x20000000u && address > 0x20000000u-bytes) ||
        !media_owned(b) || (write && !media_writable(b))) return false;
    if (layout->adapter && !adapter_start(layout->adapter,row,pcm,write)) return false;
    if (write) {
        ++nand.pcm_programs;
        uint16_t *count = program_counter(b);
        if (count && *count != UINT16_MAX) ++*count;
    } else ++nand.pcm_reads;
    if (layout->adapter) return true;
    nand.row = row;
    nand.write = write;
    nfc_launch(row,pcm,write);
    return true;
}

static bool nfc_corrected(unsigned offset)
{
    unsigned byte = REG8(0x400a8000u + offset + layout->status_byte);
    if ((byte & 0x80u) || (byte & 63u) > layout->correction_limit) {
        ++nand.uncorrectable;
        return false;
    }
    nand.corrected += byte & 63u;
    return true;
}

static void nfc_configure(unsigned sector, unsigned count, bool ecc, bool dma)
{
    uint32_t cfg = 0xa600u | count;
    if (ecc) cfg |= 0x002e0000u |
        ((uint32_t)((sector==0x840u ? 0x8f8u : sector)>>3)<<22);
    if (dma) cfg |= 1u<<20;
    NFC(0x2c) = sector;
    NFC(0x30) = cfg;
}

static int nfc_poll(void *context)
{
    (void)context;
    if (layout->adapter) {
        bool programming = layout->adapter->write;
        int result = adapter_poll(layout->adapter);
        if (result==1 && programming) ++nand.pcm_programs_done;
        return result;
    }
    if (!(NFC(0x38) & (1u << 29))) return 0;
    __asm volatile("dmb" ::: "memory");
    if (nand.write) {
        if (NFC(0x1c) & 1u) return PAGE_PROGRAM_FAILURE;
        ++nand.pcm_programs_done;
        return 1;
    }
    if (nfc_corrected(layout->ecc_offset)) return 1;
    return PAGE_ECC_FAILURE;
}

static bool nfc_command(uint32_t cmd)
{
    NFC(0x38) |= 0xe0000;
    NFC(4) = cmd | 1;
    uint32_t start = ticks();
    while (!(NFC(0x38) & (1u << 29)))
        if (ticks() - start >= (layout ? layout->timeout_ticks : 50u*BUS_KHZ)) return false;
    return true;
}

static bool nfc_identify(void)
{
    SIM(0x30) |= 0x100;
    SIM(4) &= 0x3fffffffu;
    SIM(0x68) |= 1u << 28;
    PCR(2,16) = PCR(2,17) = 0x640;
    for (unsigned i = 8; i <= 10; ++i) PCR(3,i) = 0x640;
    for (unsigned i = 5; i <= 11; ++i) PCR(2,i) = 0x540;
    PCR(3,4) = PCR(3,5) = 0x540;
    NFC(0x0c) = 0x11000000u;
    NFC(0x2c) = 0x840;
    NFC(0x30) = 0x001ea601u;
    NFC(0x38) |= 0x300000u;
    NFC(0x14) = NFC(0x28) = 0;
    if (!nfc_command(0xff404000u) || !nfc_command(0x90480400u)) return false;
    uint32_t first = NFC(0x18), second = NFC(0x1c);
    for (unsigned i=0; i<4; ++i) detected_nand_id[i] = first >> (24u-8u*i);
    detected_nand_id[4] = second >> 24;
    if (!nand_recognized(detected_nand_id[0],detected_nand_id[1])) return false;
    nand_id_present = true;
    return true;
}

static NandProfile probed_profile;
static NandEvidence probed_evidence;
static uint32_t expected_row;
static uint32_t probed_claimed[BLOCK_WORDS];
static uint32_t probed_erasing;
static BlockProbe probed_scan, probed_warm_scan;
static uint32_t warm_scan_started, warm_scan_reads;
static bool warm_calibrated;
static uint32_t probed_warm_block;
static ProbeStatus probed_warm_status;
static bool nfc_raw_pending;

static const NandEvidence *probed_read_evidence(const NandProfile *g)
{
    return g == &probed_profile ? &probed_evidence : NULL;
}

static int nfc_raw_blank_page(uint32_t row, bool *marked_bad)
{
    static uint32_t config, size, started, active_row;
    if (!nfc_raw_pending) {
        active_row = row;
        config = NFC(0x30);
        size = NFC(0x2c);
        REG32(0x400a8000u) = 0;
        nfc_configure(0x840u,1u,false,false);
        NFC(8) = 0;
        NFC(0x0c) = 0x11000000u | row;
        NFC(0) = 0x30700000u;
        NFC(0x38) |= 0xe0000;
        started = ticks();
        nfc_raw_pending = true;
        ++nand.raw_reads;
        __asm volatile("dmb" ::: "memory");
        NFC(4) = 0x007efa01u;
        return 2;
    }
    bool ready = (NFC(0x38)&(1u<<29))!=0;
    if (row != active_row) {
        if (ready) {
            __asm volatile("dmb" ::: "memory");
            NFC(0x2c) = size;
            NFC(0x30) = config;
            nfc_raw_pending = false;
        }
        return -1;
    }
    if (!ready) return ticks()-started<layout->timeout_ticks ? 2 : -1;
    nfc_raw_pending = false;
    __asm volatile("dmb" ::: "memory");
    int blank = 1;
    for (unsigned i=0; i<0x840u/4u; ++i)
        if (REG32(0x400a8000u+4u*i)!=UINT32_MAX) {
            blank = 0;
            break;
        }
    *marked_bad = REG8(0x400a8000u+(2048u^3u)) != 0xffu;
    NFC(0x2c) = size;
    NFC(0x30) = config;
    return blank;
}

static ProbeStatus probed_warm_blank(uint32_t block)
{
    if (!warm_calibrated && !probed_warm_scan.block) {
        warm_scan_started=ticks();
        warm_scan_reads=nand.raw_reads;
    }
    ProbeStatus status=probe_block(&probed_warm_scan,block,
                                   probed_profile.marker_count,nfc_raw_blank_page);
    if (status==PROBE_ERASED || status==PROBE_DIRTY) {
        if (status==PROBE_ERASED && !warm_calibrated) {
            unsigned count=nand.raw_reads-warm_scan_reads;
            if (count) {
                uint32_t duration=(ticks()-warm_scan_started)/count;
                unsigned lead=2u*(duration/10240u + !!(duration%10240u)) + 8u;
                pages.warm_at=64u-(lead>56u ? 56u : lead);
                warm_calibrated=true;
            }
        }
        probed_warm_block=block;
        probed_warm_status=status;
    }
    return status;
}

static bool probed_warm_busy(void)
{
    return nfc_raw_pending;
}

static ProbeStatus probed_claim_blank(uint32_t block)
{
    if (!media_owned(block) || marked(pages.quarantined,block)) return PROBE_ERROR;
    if (probed_warm_block==block) {
        probed_warm_block=0;
        mark(probed_claimed,block);
        if (probed_warm_status==PROBE_ERASED)
            expected_row=block*NAND_BLOCK_PAGES;
        return probed_warm_status;
    }
    if (marked(probed_claimed,block)) return PROBE_DIRTY;
    ProbeStatus result = probe_block(&probed_scan,block,probed_profile.marker_count,nfc_raw_blank_page);
    if (result==PROBE_ERASED || result==PROBE_DIRTY) mark(probed_claimed,block);
    if (result==PROBE_ERASED) expected_row = block*NAND_BLOCK_PAGES;
    return result;
}

static bool probed_reserve_row(uint32_t row)
{
    unsigned block = row / NAND_BLOCK_PAGES;
    if (!block || block >= probed_profile.blocks ||
        marked(pages.quarantined,block)) return false;
    if (!marked(probed_claimed,block) || !media_owned(block) ||
        !media_writable(block)) return false;
    if (row != expected_row) return false;
    ++expected_row;
    return true;
}

static bool factory_initialize_missing(void)
{
    if (probed_profile.page_bytes!=2048u || probed_profile.spare_bytes!=64u)
        return false;
    nfc_configure(0x840u,1u,false,false);
    NFC(0x38) |= 0xe0000u;
    NFC(0x30) &= ~0x000e0000u;
    NFC(8) = 0;
    NFC(0x0c) = 0x11000000u;
    NFC(4) = 0x604eda00u;
    NFC(0) = 0xd0700000u;
    __asm volatile("dmb" ::: "memory");
    NFC(4) |= 1u;
    ++nand.erase_commands;
    uint32_t start = ticks();
    while (!(NFC(0x38)&(1u<<29)))
        if (ticks()-start >= layout->erase_timeout_ticks) return false;
    if (NFC(0x1c)&1u) return false;
    ++nand.erase_done;
    nfc_configure(0x840u,1u,true,true);
    bool marker = false;
    int blank;
    uint32_t *factory = (uint32_t *)pages.dma;
    for (unsigned i=0; i<PAGE_WORDS; ++i) factory[i]=0;
    factory[0]=0x7ced1770u;
    unsigned count=1;
    for (unsigned b=1; b<probed_profile.blocks; ++b) {
        if (b==probed_profile.blocks/2u) continue;
        for (unsigned page=0; page<2u; ++page) {
            start=ticks();
            do {
                blank=nfc_raw_blank_page(b*NAND_BLOCK_PAGES+page,&marker);
            } while (blank==2 && ticks()-start<layout->timeout_ticks);
            if (blank<0 || blank==2) return false;
            if (marker) {
                if (count==PAGE_WORDS) return false;
                factory[count++]=b;
                break;
            }
        }
    }
    nfc_configure(0x840u,1u,true,true);
    nfc_launch(0,pages.dma,true);
    ++nand.pcm_programs;
    start=ticks();
    while (!(NFC(0x38)&(1u<<29)))
        if (ticks()-start >= layout->timeout_ticks) return false;
    if (NFC(0x1c)&1u) return false;
    ++nand.pcm_programs_done;
    nfc_launch(0,pages.dma,false);
    start=ticks();
    while (!(NFC(0x38)&(1u<<29)))
        if (ticks()-start >= layout->timeout_ticks) return false;
    __asm volatile("dmb" ::: "memory");
    return nfc_corrected(0x8f8u) && ((uint32_t *)pages.dma)[0]==0x7ced1770u;
}

static bool probed_quarantine(uint32_t block)
{
    if (!block || block >= probed_profile.blocks) return false;
    mark(pages.quarantined,block);
    return true;
}

static bool probed_erase_start(uint32_t block)
{
    if (!block || block >= probed_profile.blocks || probed_erasing ||
        marked(pages.quarantined,block) || !marked(probed_claimed,block)) return false;
    probed_erasing = block;
    nfc_configure(0x840,1,false,false);
    NFC(0x38) |= 0xe0000u;
    NFC(0x30) &= ~0x000e0000u;
    NFC(8) = 0;
    NFC(0x0c) = 0x11000000u | block*NAND_BLOCK_PAGES;
    NFC(4) = 0x604eda00u;
    NFC(0) = 0xd0700000u;
    __asm volatile("dmb" ::: "memory");
    NFC(4) |= 1u;
    ++nand.erase_commands;
    if (probed_layout.erase_counts &&
        probed_layout.erase_counts[block] != UINT16_MAX)
        ++probed_layout.erase_counts[block];
    return true;
}

static int probed_erase_poll(void)
{
    if (!probed_erasing) return -1;
    if (!(NFC(0x38) & (1u << 29))) return 0;
    unsigned block = probed_erasing;
    probed_erasing = 0;
    bool okay = !(NFC(0x1c) & 1u);
    if (!layout->adapter) nfc_configure(0x840u,1,true,true);
    if (!okay) return BLOCK_ERASE_FAILURE;
    ++nand.erase_done;
    mark(probed_claimed,block);
    expected_row = block*NAND_BLOCK_PAGES;
    return 1;
}

static const BlockRecycler probed_recycler = {
    .start=probed_erase_start, .poll=probed_erase_poll
};

static const MediaLayout *board_media(const uint8_t id[5])
{
    if (!nand_oem_profile(&probed_profile,id)) return NULL;
    probed_evidence = (NandEvidence){
        .id_bytes=5, .retired=journal.retired,
        .retired_words=probed_profile.blocks/32u, .factory_list_only=true
    };
    for (unsigned i=0; i<5u; ++i)
        probed_evidence.id[i] = id[i];
    probed_layout = (MediaLayout){
        .profile=&probed_profile,
        .commissioned=true,
        .read_evidence=probed_read_evidence,
        .timeout_ticks=BUS_KHZ*5u,
        .erase_timeout_ticks=BUS_KHZ*100u,
        .ecc_offset=0x8f8u,
        .status_byte=4, .correction_limit=32,
        .claim_blank_block=probed_claim_blank,
        .warm_claim=probed_warm_blank,.warm_busy=probed_warm_busy,
        .reserve_blank_row=probed_reserve_row,
        .quarantine=probed_quarantine, .quarantined=pages.quarantined,
        .recycler=&probed_recycler
    };
    return &probed_layout;
}

static bool probed_prepare_pool(const uint32_t bad[BLOCK_WORDS])
{
    unsigned count = oem_pool(nand.probe.allowed,bad,probed_profile.blocks,
                              (const uint32_t *)0x60000u,(0x7c000u-0x60000u)/4u,settings);
    probed_layout.allowed_pcm = nand.probe.allowed;
    probed_layout.pool = (PageRegion){ .count=count };
    return count!=0;
}

static bool flash_supply(void *ctx)
{
    (void)ctx;
    return power_good && !storage_fault;
}

static bool flash_window(void *ctx, bool erase)
{
    Journal *j = ctx;
    (void)erase;
    return power_good && !storage_fault && j->io==IO_NONE;
}

static bool media_init(void)
{
    if (!nfc_identify()) return false;
    layout = board_media(detected_nand_id);
    if (!layout || !layout->profile || !layout->read_evidence ||
        (!layout->adapter && (layout->ecc_offset < 0x840 || layout->ecc_offset > 0x8f8 ||
        (layout->ecc_offset & 7u) || layout->status_byte >= 8 ||
        !layout->correction_limit || layout->correction_limit > 32)) ||
        !layout->timeout_ticks || layout->timeout_ticks > 50u*BUS_KHZ) return false;
    const NandProfile *g = layout->profile;
    if (layout->program_counts ? layout->program_count_blocks != g->blocks :
        layout->program_count_blocks != 0) return false;
    const BlockRecycler *recycler = layout->recycler;
    if (recycler && (!recycler->start || !recycler->poll ||
                     !layout->erase_timeout_ticks)) return false;
    if (!nand_recognized(g->id[0],g->id[1]) || g->ce || g->rb ||
        g->id_bytes != 5u || !g->qualified ||
        g->blocks != (g->id[1]==0xdcu ? 4096u : 2048u) ||
        g->page_bytes != 2048u || g->spare_bytes != 64u ||
        g->ecc_bits != 4u || g->marker_count != 2u ||
        (layout->adapter && !layout->adapter->verify_write &&
         !layout->adapter->program_status_checked) ||
        (layout->adapter && layout->adapter->direct_buffer &&
         (layout->adapter->verify_write ||
          !layout->adapter->program_status_checked)) ||
        (!layout->adapter && (g->page_bytes != 2048 ||
         g->spare_bytes < 64 || g->spare_bytes > 128 ||
         g->marker_byte >= 4u ||
         layout->ecc_offset != 0x8f8u ||
         layout->correction_limit < 4u*g->ecc_bits)))
        return false;
    for (unsigned i=0; i<5; ++i)
        if (detected_nand_id[i] != g->id[i]) return false;
    const NandEvidence *d = layout->read_evidence(g);
    uint32_t start = ticks();
    // The OEM factory list uses the original 2048 + 64 layout on row zero.
    nfc_configure(0x840,1,true,true);
    if (NFC(0x2c)!=0x840u ||
        (NFC(0x30)&0x7ffe000fu)!=((0x8f8u>>3)<<22 | 0x003e0001u)) return false;
    nfc_launch(0,pages.dma,false);
    while (!(NFC(0x38) & (1u << 29)))
        if (ticks()-start >= layout->timeout_ticks) return false;
    __asm volatile("dmb" ::: "memory");
    uint32_t *factory = (uint32_t *)pages.dma;
    if (factory[0]==0x7ced1770u) {
        if (!nfc_corrected(0x8f8u)) return false;
    } else if (layout!=&probed_layout || !factory_initialize_missing()) return false;
    if (!layout->adapter) nfc_configure(0x840u,1,true,true);
    uint32_t bad[BLOCK_WORDS];
    factory_valid = nand_exclusions(g,d,factory,bad);
    if (!factory_valid) return false;
    if (layout == &probed_layout && !probed_prepare_pool(bad)) return false;
    for (unsigned i=1; i<PAGE_WORDS; ++i)
        nand.factory_entries[i-1] = (uint16_t)factory[i];
    if ((!layout->commissioned && layout != &probed_layout) ||
        !layout->claim_blank_block || !layout->reserve_blank_row ||
        !layout->quarantine || !layout->quarantined) return false;
    PagePort port = {NULL,nfc_start,nfc_poll,layout->timeout_ticks};
    if (!paged_init_pool(&pages,&looper,layout->pool,g->blocks,g->page_bytes == 4096,
                    layout->allowed_pcm,bad,
                    port,SAMPLE_RATE*300u,SAMPLE_RATE,PRESS_FRAMES)) return false;
    if (layout == &probed_layout) {
        probed_layout.allowed_pcm = pages.permitted;
        probed_evidence.parameters = NULL;
        probed_evidence.parameter_bytes = 0;
        if (!layout->adapter && g->blocks == NAND_BLOCKS) {
            __builtin_memset(nand.erase_counts,0,sizeof nand.erase_counts);
            probed_layout.erase_counts = nand.erase_counts;
        } else if (g->blocks > NAND_BLOCKS)
            __builtin_memset(nand.upper_program_counts,0,sizeof nand.upper_program_counts);
    }
    if (!journal_init(&journal,&pages,df_crc(g->blocks,g->id,g->id_bytes))) return false;
    for (unsigned i=0; i<g->blocks/32; ++i)
        pages.quarantined[i] = layout->quarantined[i];
    pages.claim = layout->claim_blank_block;
    pages.warm_claim=layout->warm_claim;
    pages.warm_busy=layout->warm_busy;
    if (recycler) {
        recycle = *recycler;
        recycle.start = recycle_start;
        recycle.timeout = layout->erase_timeout_ticks;
        pages.recycler = &recycle;
    }
    pages.reserve_row = layout->reserve_blank_row;
    pages.quarantine = layout->quarantine;
    if (layout->commissioned)
        df_prepare(&journal.flash,true,flash_supply,flash_window,&journal);
    return journal_mount(&journal,&looper);
}

static void pin(unsigned port, unsigned n, bool high)
{
    GPIO(port, high ? 4 : 8) = 1u << n;
}

static void gpio_init(void)
{
    GPIO(2, 0x14) &= ~2u;
    PCR(2, 1) = 0x100;
    const uint8_t outputs[][2] = {{2,3},{2,4},{0,28},{1,18},{1,23},{2,0}};
    for (unsigned i = 0; i < sizeof outputs / sizeof outputs[0]; ++i) {
        unsigned port = outputs[i][0], n = outputs[i][1];
        pin(port, n, port == 2 && n == 0);
        PCR(port, n) = 0x100;
        GPIO(port, 0x14) |= 1u << n;
    }
    gpio_ready = true;
    relay_mode = -1;
    REG32(0x400bb008) = 4;
    REG32(0x400bb000) = 20;
}

static void relay_service(uint32_t now, bool enabled)
{
    if (relay_pulsing && now - relay_since >= 4u * BUS_KHZ) {
        GPIO(1,8) = (1u << 18) | (1u << 23);
        relay_pulsing = false;
    }
    if (relay_mode == (int)enabled || relay_pulsing) return;
    GPIO(1,8) = (1u << 18) | (1u << 23);
    pin(1, enabled ? 18 : 23, true);
    relay_since = now;
    relay_mode = enabled;
    relay_pulsing = true;
}

static void adc_service(void)
{
    uint32_t channel = REG32(0x400bb000);
    if (!(channel & 128u)) return;
    uint16_t value = REG32(0x400bb010) & 4095u;
    if ((channel & 31u) == 20) {
        gain = level_update(&knob, value);
        REG32(0x400bb000) = 14;
    } else {
        supply = value;
        supply_tick = ticks();
        if (value < 1580 && power_good) {
            power_good = false;
            write_enabled = false;
            storage_fault = true;
        }
        supply_sum -= supply_history[supply_at];
        supply_sum += value;
        supply_history[supply_at] = value;
        supply_at = (supply_at + 1u) & 63u;
        if (supply_count < 64) supply_count++;
        REG32(0x400bb000) = 20;
    }
}

static bool supply_ready(void)
{
    uint32_t start = ticks(), previous = start;
    unsigned valid = 0;
    while (ticks() - start < 2000u * BUS_KHZ) {
        uint32_t now = ticks();
        if (now - previous < BUS_KHZ) continue;
        previous = now;
        uint32_t last_sample = supply_tick;
        adc_service();
        if (last_sample == supply_tick) {
            if (now-supply_tick > 5u*BUS_KHZ) valid = 0;
            continue;
        }
        if (supply_count == 64 && supply_sum > 1780u * 64 && supply >= 1580) {
            if (++valid == 100) return true;
        } else valid = 0;
    }
    return false;
}

static void ui_service(uint32_t now)
{
    static uint32_t previous = 1u;
    if (!power_good) {
        if (previous != 1u) {
            GPIO(2,8) = previous & ~1u;
            previous = 1u;
        }
        GPIO(2,4) = 1u;
        relay_service(now,false);
        return;
    }
    uint32_t status = atomic_load_explicit(&ui_status,memory_order_relaxed);
    LoopMode mode = status & 7u;
    uint32_t path = atomic_load_explicit(&test_path,memory_order_relaxed);
    bool safe = atomic_load_explicit(&storage_fault,memory_order_relaxed) ||
        atomic_load_explicit(&recovering,memory_order_relaxed);
    if (safe) { mode = LOOP_EMPTY; path = 0; }
    bool blink = status & 8u;
    bool stored = mode == LOOP_STOP &&
        !atomic_load_explicit(&pages.single_tap,memory_order_relaxed) &&
        ((now / (250u * BUS_KHZ)) & 1u);
    bool red = atomic_load_explicit(&storage_fault,memory_order_relaxed) ?
        (now / (50u * BUS_KHZ)) & 1u : !blink && (mode == LOOP_RECORD || mode == LOOP_DUB);
    bool green = stored || (!blink && mode == LOOP_PLAY);
    static uint32_t pulse, since;
    if (atomic_load_explicit(&pages.led_pulse,memory_order_relaxed)) {
        pulse = atomic_exchange_explicit(&pages.led_pulse,0,memory_order_relaxed);
        since = now;
    }
    if (pulse >= 2000u) {
        unsigned flashes = pulse%1000u;
        if (now-since >= 200u*BUS_KHZ*flashes) pulse = 0;
    } else if (pulse && now-since >= pulse*BUS_KHZ) pulse = 0;
    if (!safe && pulse>=2000u) {
        bool on = ((now-since)/(100u*BUS_KHZ) & 1u)==0u;
        red = on && pulse<3000u;
        green = on && pulse>=3000u;
    } else if (storage_fault) green = (now / (120u*BUS_KHZ)) & 1u;
    else if (!safe && pages.unsaved) red = (now / (200u*BUS_KHZ)) & 1u;
    else if (path) {
        red = (now / (450u*BUS_KHZ)) & 1u;
        green = false;
    } else if (pulse == 1000 && mode == LOOP_EMPTY) red = green = true;
    else if (pulse == 340 && mode == LOOP_PLAY) {
        unsigned tick = (now-since)/(50u*BUS_KHZ);
        green = tick == 1u || tick >= 3u;
    }
    uint32_t outputs = (red << 3) | (green << 4) | (path != 2);
    if (outputs != previous) {
        GPIO(2,8) = previous & ~outputs;
        GPIO(2,4) = outputs & ~previous;
        previous = outputs;
    }
    relay_service(now, path != 0 || mode != LOOP_EMPTY);
}

static RAMCODE void audio_irq(void)
{
    static int32_t output;
    static uint32_t remote_since, remote;
    uint32_t start = REG32(0xe0001004);
    bool high = (GPIO(2,0x10) & 2u) != 0;
    uint32_t status = SAI(0);
    uint32_t rx = SAI(0x80);
    if (rx & 0x1c0000u) SAI(0x80) = rx;
    if (status & 0x1c0000u) SAI(0) = status;
    if (rx & 0xc0000u) ++audio_errors;
    if (status & 0xc0000u) ++audio_errors;
    if ((status & 0x60000u)!=0x20000u) goto complete;
    uint32_t left = SAI(0xa0);
    uint32_t right = SAI(0xa0);
    SAI(0x20) = (uint32_t)output;
    SAI(0x20) = (uint32_t)output;
    uint32_t request = atomic_load_explicit(&simulated_switch,memory_order_relaxed);
    if (request) {
        atomic_store_explicit(&simulated_switch,0,memory_order_relaxed);
        remote = request == 3 ? 0 : request;
        remote_since = ticks();
    }
    if (remote && ticks()-remote_since >= (remote==2 ? 50u : 13000u)*BUS_KHZ) remote = 0;
    if (remote) high = remote == 2;
    uint32_t path = atomic_load_explicit(&test_path,memory_order_relaxed);
    if (atomic_load_explicit(&reset_loops_request,memory_order_relaxed) &&
        atomic_exchange_explicit(&reset_loops_request,false,memory_order_acq_rel)) {
        looper.transport = (Transport){.limit=looper.transport.limit};
        pages.peak[pages.current] = pages.peak[pages.alternate] = 0;
        paged_action(&pages,&looper,LOOP_CLEAR);
    }
    if (atomic_load_explicit(&restart_request,memory_order_acquire)) {
        output = ditto_custom_render_wet(&looper.audio,0,false);
        goto complete;
    }
    if (atomic_load_explicit(&recovering,memory_order_acquire)) {
        output = 0;
        goto complete;
    }
    if (atomic_load_explicit(&storage_fault,memory_order_relaxed)) {
        output = ditto_custom_render_wet(&looper.audio,0,false);
        goto complete;
    }
    int32_t input = codec_input(left,right);
    if (path) {
        output = (int32_t)(0u - (left + 1u)) >> (path - 1u);
        goto complete;
    }
    // The converter consumes only the upper 24 bits. Avoid truncation bias
    // after knob scaling, without ever routing the DAC word back into DUB.
    output = pcm24(paged_frame(&pages,&looper,input,high,
                              atomic_load_explicit(&gain,memory_order_relaxed)));
    if (pages.failed) storage_fault = true;
    uint32_t phase = looper.transport.phase;
    if (!(looper.clock & 63u)) {
        atomic_store_explicit(&reported_length,looper.transport.length,memory_order_relaxed);
        atomic_store_explicit(&reported_clips,looper.audio.clipped_frames + pages.sum_saturations,memory_order_relaxed);
        atomic_store_explicit(&reported_rejections,pages.rejected,memory_order_relaxed);
    }
    unsigned ui = (phase << 4) | looper.transport.mode |
        ((looper.transport.length >= 0x5b8e && phase < 0xdbb) ? 8u : 0u);
    atomic_store_explicit(&ui_status,ui,memory_order_relaxed);
complete:;
    uint32_t elapsed = REG32(0xe0001004) - start;
    if (elapsed > max_cycles) max_cycles = elapsed;
    if (elapsed >= 120000000u/SAMPLE_RATE) ++audio_overruns;
    __asm volatile("dsb" ::: "memory");
}

static void audio_init(void)
{
    for (unsigned i = 6; i <= 12; ++i) PCR(4,i) = 0x400;
    if (!layout) PCR(2,11) = 0x400;
    for (unsigned side = 0; side <= 0x80; side += 0x80) {
        SAI(side) = 0x03000000;
        SAI(side) = 0x101f0000;
        SAI(side+0x60) = 0;
        SAI(side+4) = 0;
        SAI(side+8) = 0x07000001u | (side ? 0x40000000u : 0u);
        SAI(side+12) = 1u << 16;
        SAI(side+16) = 0x11f1bu;
        SAI(side+20) = 0x1f1f1f00;
    }
    SAI(0x100) = 0x01000000u;
    SAI(0x104) = 0;
    SAI(0x100) |= 1u << 30;
    SAI(0x80) |= 1u << 31;
    SAI(0) |= 1u << 31;
    pin(0,28,true);
    SAI(0) |= 0x600u;
}

static const uint8_t device_descriptor[] = {
    18,1,0x10,1,0,0,0,16,0x20,0x12,0x26,0,0,1,1,2,3,1
};
static const uint8_t configuration[] = {
    9,2,101,0,2,1,0,0xc0,0,
    9,4,0,0,0,1,1,0,0, 9,36,1,0,1,9,0,1,1,
    9,4,1,0,2,1,3,0,0, 7,36,1,0,1,65,0,
    6,36,2,1,1,0, 6,36,2,2,2,0,
    9,36,3,1,3,1,2,1,0, 9,36,3,2,4,1,1,1,0,
    9,5,2,2,64,0,0,0,0, 5,37,1,1,1,
    9,5,0x81,2,64,0,0,0,0, 5,37,1,1,3
};
_Static_assert(sizeof configuration == 101, "MIDI configuration");

typedef struct {
    volatile uint32_t status;
    uint8_t *buffer;
} UsbBuffer;

__attribute__((section(".bdt"),aligned(512))) static UsbBuffer bdt[64];
static uint8_t ep0_rx[16], ep0_tx[16], midi_rx[64], midi_tx[64];
static struct {
    const uint8_t *data;
    uint8_t reply[64];
    unsigned remaining, tx_odd, rx_odd, next_pid;
    volatile unsigned out_odd, in_odd, out_pid, in_pid;
    volatile bool halt_in, halt_out;
    uint8_t address;
    volatile uint8_t configured;
    bool zlp, addressing, sending;
} usb;
static volatile uint32_t usb_errors;
static _Atomic unsigned rx_ready;
static _Atomic bool tx_idle, bus_reset, usb_asleep;

static void arm_buffer(unsigned slot, uint8_t *bytes, unsigned count, unsigned data1)
{
    bdt[slot].buffer = bytes;
    __asm volatile("dmb" ::: "memory");
    bdt[slot].status = (count << 16) | 0x88u | (data1 << 6);
}

static void control_next(void)
{
    unsigned count = usb.remaining > 16 ? 16 : usb.remaining;
    for (unsigned i = 0; i < count; ++i) ep0_tx[i] = *usb.data++;
    usb.remaining -= count;
    if (!count) usb.zlp = false;
    arm_buffer(2 + usb.tx_odd, ep0_tx, count, usb.next_pid);
    usb.next_pid ^= 1;
    usb.sending = true;
}

static void midi_enable(bool enabled)
{
    USB(0xc4) = USB(0xc8) = 0;
    for (unsigned i = 6; i <= 9; ++i) bdt[i].status = 0;
    usb.in_pid = usb.out_pid = 0;
    usb.halt_in = usb.halt_out = false;
    usb.configured = enabled;
    bus_reset = true;
    USB(0xc4) = enabled ? 0x15 : 0;
    USB(0xc8) = enabled ? 0x19 : 0;
    rx_ready = 0;
    tx_idle = true;
    if (enabled) arm_buffer(8 + usb.out_odd, midi_rx, 64, usb.out_pid);
}

static bool control_setup(void)
{
    static const char *const strings[] = {"","TC Electronic","Ditto Looper","N/A"};
    unsigned request = (ep0_rx[0] << 8) | ep0_rx[1];
    unsigned value = ep0_rx[2] | (ep0_rx[3] << 8);
    unsigned index = ep0_rx[4] | (ep0_rx[5] << 8);
    unsigned length = ep0_rx[6] | (ep0_rx[7] << 8);
    uint8_t *r = usb.reply;
    usb.addressing = usb.sending = false;
    usb.next_pid = 1;
    usb.data = r;
    usb.remaining = 0;
    bdt[2].status = bdt[3].status = 0;
    switch (request) {
    case 0x8006:
        if (value == 0x100) {
            usb.data = device_descriptor;
            usb.remaining = sizeof device_descriptor;
        } else if (value == 0x200) {
            usb.data = configuration;
            usb.remaining = sizeof configuration;
        } else if (value >= 0x300 && value <= 0x303) {
            const char *s = strings[value & 255u];
            r[1] = 3;
            unsigned i = 2;
            if (value == 0x300) { r[i++] = 9; r[i++] = 4; }
            while (*s && i + 2 <= sizeof usb.reply) {
                r[i++] = *s++;
                r[i++] = 0;
            }
            usb.remaining = r[0] = i;
        } else return false;
        break;
    case 5:
        if (value > 127 || length || index || usb.configured) return false;
        usb.addressing = true;
        usb.address = value;
        break;
    case 9:
        if (value > 1 || length || index) return false;
        midi_enable(value != 0);
        break;
    case 0x8008:
    case 0x810a:
        if (value || length != 1 || (request == 0x8008 ? index != 0 :
            (!usb.configured || index > 1))) return false;
        r[0] = request == 0x8008 ? usb.configured : 0;
        usb.remaining = 1;
        break;
    case 0x010b:
        if (value || length || !usb.configured || index > 1) return false;
        if (index == 1) midi_enable(true);
        break;
    case 0x8000:
    case 0x8100:
    case 0x8200:
        if (value || length != 2) return false;
        if (request == 0x8000 && index) return false;
        if (request == 0x8100 && (!usb.configured || index > 1)) return false;
        if (request == 0x8200 && index != 0 && index != 0x80 &&
            (!usb.configured || (index != 2 && index != 0x81))) return false;
        r[0] = request == 0x8000 || (request == 0x8200 &&
            ((index == 2 && usb.halt_out) || (index == 0x81 && usb.halt_in)));
        r[1] = 0;
        usb.remaining = 2;
        break;
    case 0x0201:
    case 0x0203: {
        if (value || length || !usb.configured || (index != 2 && index != 0x81))
            return false;
        bool in = index == 0x81, halt = request == 0x0203;
        unsigned reg = in ? 0xc4 : 0xc8;
        if (in) usb.halt_in = halt;
        else usb.halt_out = halt;
        if (halt) USB(reg) |= 2u;
        else {
            USB(reg) = 0;
            if (in) {
                usb.in_pid = 0;
                if (!tx_idle) bdt[6 + usb.in_odd].status &= ~0x40u;
            } else {
                usb.out_pid = 0;
                if (!rx_ready) arm_buffer(8 + usb.out_odd,midi_rx,64,0);
            }
            __asm volatile("dmb" ::: "memory");
            USB(reg) = in ? 0x15 : 0x19;
        }
        break;
    }
    default:
        return false;
    }
    usb.zlp = usb.remaining < length && !(usb.remaining & 15u);
    if (usb.remaining > length) usb.remaining = length;
    control_next();
    return true;
}

static void usb_reset(void)
{
    USB(0x100) &= ~0x80u;
    USB(0x10c) &= ~0x20u;
    USB(0x84) &= ~0x20u;
    usb_asleep = false;
    USB(0x94) |= 2;
    USB(0x98) = 0;
    for (unsigned i = 0; i < 12; ++i) bdt[i].status = 0;
    usb.tx_odd = usb.rx_odd = usb.in_odd = usb.out_odd = 0;
    usb.sending = usb.addressing = false;
    midi_enable(false);
    bus_reset = true;
    USB(0xc0) = 0x0d;
    arm_buffer(0, ep0_rx, 16, 0);
    USB(0x94) = 1;
}

static void usb_irq(void)
{
    unsigned pending = USB(0x80) & USB(0x84);
    if (pending & 1u) {
        USB(0x80) = 0xff;
        usb_reset();
        goto complete;
    }
    if (pending & 2u) {
        USB(0x88) = USB(0x88);
        USB(0x80) = 2;
        usb_errors++;
    }
    if (pending & 0x80u) {
        USB(0xc0) &= ~2u;
        USB(0x80) = 0x80;
    }
    if (pending & 0x10u) {
        atomic_store_explicit(&simulated_switch,3,memory_order_relaxed);
        USB(0x80) = 0x20;
        USB(0x80) = 0x10;
        usb_asleep = true;
        USB(0x10c) |= 0x20u;
        USB(0x100) |= 0x80u;
        USB(0x84) |= 0x20u;
    }
    if ((pending & 0x20u) || (usb_asleep && (USB(0x10c)&2u))) {
        USB(0x100) &= ~0x80u;
        USB(0x10c) &= ~0x20u;
        USB(0x80) = 0x20;
        USB(0x84) &= ~0x20u;
        usb_asleep = false;
    }
    if (!(pending & 8u)) goto complete;
    unsigned slot = USB(0x90) >> 2;
    uint32_t status = slot < 12 ? bdt[slot].status : 0;
    unsigned size = status >> 16;
    __asm volatile("dmb" ::: "memory");
    if (slot < 2) {
        usb.rx_odd = slot ^ 1u;
        if (((status >> 2) & 15u) == 13u && (size != 8 || !control_setup()))
            USB(0xc0) |= 2;
        arm_buffer(usb.rx_odd, ep0_rx, 16, 1);
    } else if (slot < 4) {
        usb.tx_odd = (slot & 1u) ^ 1u;
        if (usb.addressing) {
            USB(0x98) = usb.address;
            usb.addressing = false;
        }
        if (usb.sending && (usb.remaining || usb.zlp)) control_next();
        else usb.sending = false;
    } else if (slot == 6 || slot == 7) {
        usb.in_odd ^= 1;
        usb.in_pid ^= 1;
        tx_idle = true;
    } else if (slot == 8 || slot == 9) {
        usb.out_odd ^= 1;
        usb.out_pid ^= 1;
        if (size && size <= 64 && !(size & 3u)) rx_ready = size;
        else arm_buffer(8 + usb.out_odd, midi_rx, 64, usb.out_pid);
    } else usb_errors++;
    USB(0x80) = 8;
    USB(0x94) &= ~0x20u;
complete:
    __asm volatile("dsb" ::: "memory");
}

static void usb_init(void)
{
    uint32_t address = (uint32_t)(uintptr_t)bdt;
    USB(0x84) = 0;
    USB(0x100) = 0;
    USB(0x10c) |= 0x40;
    USB(0x9c) = address >> 8;
    USB(0xb0) = address >> 16;
    USB(0xb4) = address >> 24;
    USB(0x108) = 0x10;
    usb_reset();
    USB(0x80) = 0xff;
    USB(0x8c) = 0xbf;
    USB(0x84) = 0x9b;
    USB(0x1c) = 0x84;
}

static void publish_midi(unsigned count)
{
    REG32(0xe000e188) = 1u << 9;
    __asm volatile("dsb\nisb" ::: "memory");
    if (usb.configured && !bus_reset) {
        if (count) {
            tx_idle = false;
            arm_buffer(6 + usb.in_odd,midi_tx,count,usb.in_pid);
        } else {
            rx_ready = 0;
            arm_buffer(8 + usb.out_odd,midi_rx,64,usb.out_pid);
        }
    }
    REG32(0xe000e108) = 1u << 9;
}

static void midi_service(void)
{
    static unsigned offset;
    if (bus_reset && atomic_exchange(&bus_reset, false)) {
        bootloader_key = 0;
        restart_request = 0;
        offset = diagnostics.received = 0;
        diagnostics.tx.read_position = diagnostics.tx.write_position;
        diagnostics.test = false;
        simulated_switch = 3;
        test_path = 0;
    }
    if (!usb.configured || bus_reset || usb_asleep) return;
    unsigned size = rx_ready;
    if (!usb.halt_out && size && offset < size) {
        while (offset < size && !bus_reset &&
            diagnostics.tx.write_position - diagnostics.tx.read_position <
                DITTO_CUSTOM_MIDI_QUEUE_BYTES - MIDI_REPLY_SPACE) {
            uint8_t packet[4];
            for (unsigned i=0; i<4; ++i) packet[i] = midi_rx[offset+i];
            if (bus_reset) return;
            diagnostic_packet(&diagnostics,packet);
            offset += 4;
            if (packet[0]!=4) break;
        }
        if (offset == size && !bus_reset) {
            offset = 0;
            publish_midi(0);
        }
    }
    if (tx_idle && !usb.halt_in && !bus_reset) {
        unsigned n = 0;
        while (n < 64 && ditto_custom_pop_midi_packet(&diagnostics.tx, midi_tx + n))
            n += 4;
        if (n) publish_midi(n);
    }
}

typedef struct {
    bool (*authorized)(void);
    bool (*serial)(int32_t);
    bool (*maintenance)(Command);
    bool (*inject_test_failures)(unsigned);
    bool (*test_start)(void);
    bool (*test_result)(uint32_t *, bool *);
} Workshop;

__attribute__((weak,noinline)) const Workshop *board_workshop(void)
{
    return NULL;
}

static __attribute__((noinline)) bool reboot_media_idle(void)
{
    unsigned mode = atomic_load_explicit(&ui_status,memory_order_acquire) & 7u;
    return (mode == LOOP_EMPTY || mode == LOOP_STOP) &&
        !storage_fault && !recovering && power_good && write_enabled &&
        journal.phase == JOURNAL_ONLINE && journal.io == IO_NONE &&
        !journal.saving && !journal.claiming && !journal.warm_block &&
        !nfc_raw_pending && !journal.retired_dirty &&
        journal.flash.operation == DF_IDLE && journal.log.stage == DF_READY &&
        !pages.unsaved && !pages.dirty && !pages.tail && !pages.resuming &&
        !pages.stalled && !pages.retry_event && !pages.failed &&
        !pages.active && !pages.voice && !pages.saving &&
        pages.sent == pages.done && pages.filled == pages.drained &&
        !pages.cache_writes[0] && !pages.cache_writes[1] && !pages.cache_writes[2] &&
        !(atomic_load_explicit(&pages.priority,memory_order_acquire) & 0x1000u) &&
        !atomic_load_explicit(&reset_loops_request,memory_order_acquire) &&
        !looper.pedal.pressed && !looper.pedal.changing &&
        !looper.pedal.repeat_allowed;
}

static bool request_restart(unsigned mode)
{
    REG32(0xe000e184u) = 1u << 3;
    __asm volatile("dsb\nisb" ::: "memory");
    bool ready = reboot_media_idle();
    if (ready) {
        bootloader_requested_at = ticks();
        atomic_store_explicit(&restart_request,mode,memory_order_release);
    }
    REG32(0xe000e104u) = 1u << 3;
    return ready;
}

static bool service_ready(bool enter)
{
    const Workshop *service = board_workshop();
    if (!service || !service->authorized || !service->authorized() ||
        storage_fault || recovering || pages.unsaved || !power_good || !layout || !write_enabled ||
        journal.busy || journal.warm_block || nfc_raw_pending ||
        pages.active || pages.voice || pages.sent != pages.done ||
        pages.produced-pages.consumed < (pages.length > CACHE_FRAMES ? READ_AHEAD : 0u) ||
        pages.cache_writes[0] || pages.cache_writes[1] || pages.cache_writes[2]) return false;
    REG32(0xe000e184) = 1u << 3;
    __asm volatile("dsb\nisb" ::: "memory");
    LoopMode mode = looper.transport.mode;
    bool ready = (mode == LOOP_STOP || mode == LOOP_EMPTY) && !pages.tail &&
        pages.sent == pages.done && pages.filled == pages.drained && !pages.dirty &&
        !pages.resuming &&
        !(atomic_load_explicit(&pages.priority,memory_order_acquire) & 0x1000u) &&
        !pages.stalled && !pages.retry_event &&
        !looper.pedal.pressed && !looper.pedal.changing && !looper.pedal.repeat_allowed &&
        !looper.audio.last_output && !storage_fault && !bus_reset;
    if (enter && ready) test_path = 1;
    REG32(0xe000e104) = 1u << 3;
    return ready;
}

static bool workshop_command(Command command, uint32_t n, uint32_t *out)
{
    const Workshop *service = board_workshop();
    if (!service || !diagnostics.test || !test_path || !service_ready(false)) return false;
    switch (command) {
    case SERIAL_SET:
        if (!service->serial || !service->serial((int32_t)n)) return false;
        settings = latest_complete_record((const SavedLoop *)0x7c000,1024);
        return settings && settings->payload == n;
    case CLEAR_SETTINGS:
    case CLEAR_BAD:
    case CLEAR_APP:
    case CLEAR_NAND:
        if (!service->maintenance || !service->maintenance(command)) return false;
        if (command == CLEAR_SETTINGS) settings = NULL;
        return true;
    case BAD_WRITES:
        return service->inject_test_failures && service->inject_test_failures(n);
    case TEST_NAND:
        return service->test_start && service->test_start();
    case TEST_RESULT: {
        bool wrong_device = false;
        if (!service->test_result || !service->test_result(out,&wrong_device)) return false;
        out[1] = wrong_device;
        return true;
    }
    default:
        return false;
    }
}

static bool execute_command(Command command, uint32_t n, uint32_t *out)
{
    switch (command) {
    case TEST_MODE:
        return service_ready(true);
    case MEASURE_DRY:
        if (!service_ready(false) || !test_path) return false;
        test_path = 25;
        break;
    case MEASURE_WET:
        if (!service_ready(false) || !test_path) return false;
        test_path = 2;
        break;
    case SERIAL_GET:
        if (!settings) return false;
        out[0] = settings->payload;
        break;
    case POT_VALUES:
        out[0] = knob.value;
        out[1] = supply_count ? supply_sum / supply_count : 0;
        out[2] = supply;
        break;
    case READ_ADDRESS:
        if ((n & 3u) ||
            (n >= 0x80000u && !(n >= 0x1fff0000u && n < 0x20010000u) &&
             n != 0xe000ed00u && !(n >= 0x4004804cu && n <= 0x40048060u)))
            return false;
        out[0] = REG32(n);
        break;
    case READ_FLASH_BLOCK: {
        unsigned mode = atomic_load_explicit(&ui_status,memory_order_acquire) & 7u;
        bool recovery = !write_enabled || storage_fault || recovering;
        if ((n & 63u) || n < 0x4000u || n > 0x5ffc0u ||
            (!reboot_media_idle() &&
             (!recovery || (mode != LOOP_EMPTY && mode != LOOP_STOP) ||
              !usb.configured || usb_asleep || bus_reset ||
              atomic_load_explicit(&restart_request,memory_order_acquire) ||
              journal.io != IO_NONE || journal.saving || journal.claiming ||
              journal.warm_block || nfc_raw_pending ||
              journal.flash.operation != DF_IDLE || pages.unsaved ||
              pages.active || pages.voice || pages.dirty || pages.tail ||
              pages.sent != pages.done || pages.filled != pages.drained)))
            return false;
        for (unsigned i=0; i<16u; ++i) out[i] = REG32(n+4u*i);
        break;
    }
    case BAD_ENTRIES:
        for (unsigned i = 0; i < 8; ++i) out[i] = REG16(0x60000 + (n+i)*2);
        break;
    case REMOTE_PEDAL:
        if (test_path || recovering || storage_fault) return false;
        simulated_switch = n ? 1 : 2;
        break;
    case RESET_LOOPS:
        if (!power_good || storage_fault || recovering || !write_enabled ||
            journal.phase != JOURNAL_ONLINE || pages.unsaved ||
            atomic_load_explicit(&reset_loops_request,memory_order_acquire)) return false;
        if (journal.io == IO_NONE && !journal.saving &&
            looper.transport.mode == LOOP_EMPTY && !looper.transport.length &&
            !pages.length && !journal.saved.value && !journal.retired_dirty &&
            pages.sent == pages.done && pages.filled == pages.drained &&
            !pages.dirty &&
            !(atomic_load_explicit(&pages.priority,memory_order_acquire) & 0x1000u) &&
            !pages.tail &&
            !pages.run_count[0] && !pages.run_count[1] && !pages.run_count[2] &&
            !pages.extra_count[0] && !pages.extra_count[1] && !pages.extra_count[2])
            break;
        atomic_store_explicit(&reset_loops_request,true,memory_order_release);
        break;
    case RESTART_APP:
        if (!usb.configured || usb_asleep || bus_reset ||
            atomic_load_explicit(&restart_request,memory_order_acquire) ||
            !request_restart(1u)) return false;
        break;
    case ENTER_BOOTLOADER:
        if (!usb.configured || usb_asleep || bus_reset ||
            atomic_load_explicit(&restart_request,memory_order_acquire) ||
            !reboot_media_idle()) return false;
        if (!n) {
            bootloader_key = ticks() ^ REG32(0xe0001004) ^ 0xD1770B07u;
            if (!bootloader_key) bootloader_key = 0xD1770B07u;
            bootloader_armed_at = ticks();
            out[0] = bootloader_key;
            break;
        }
        if (!bootloader_key || n != bootloader_key ||
            ticks()-bootloader_armed_at > 10000u*BUS_KHZ ||
            !df_hardware_compatible() ||
            REG32(0) != 0x2000FFF8u || REG32(4) != 0x411u ||
            REG32(0x303c) != 0x0004F244u ||
            REG32(0x3048) != 0x0F01F112u ||
            REG32(0x4004u) == UINT32_MAX) return false;
        bootloader_key = 0;
        if (!request_restart(2u)) return false;
        break;
    case ERASE_COUNTS:
    case WRITE_COUNTS: {
        if (n == 65535 && (!diagnostics.test || !service_ready(false))) return false;
        unsigned blocks = layout && layout->profile ? layout->profile->blocks : NAND_BLOCKS;
        if (command == WRITE_COUNTS && (!layout || layout->program_counts))
            blocks = layout && layout->program_counts ? layout->program_count_blocks : NAND_BLOCKS;
        if (n != 65535 && n > blocks-16) return false;
        uint16_t *erase = layout ? layout->erase_counts : NULL;
        if (n == 65535) {
            for (unsigned i=0; i<blocks; ++i) {
                uint16_t *count = command == WRITE_COUNTS ? program_counter(i) :
                    erase ? &erase[i] : NULL;
                if (count) *count = 0;
            }
            n = 0;
        }
        for (unsigned i=0; i<16; ++i) {
            uint16_t *count = command == WRITE_COUNTS ? program_counter(n+i) :
                erase ? &erase[n+i] : NULL;
            out[i] = count ? *count : 0;
        }
        break;
    }
    case FACTORY_ENTRIES:
        if (!factory_valid || n >= PAGE_WORDS) return false;
        for (unsigned i = 0; i < 16; ++i) {
            unsigned index = n+i;
            out[i] = index >= PAGE_WORDS ? 0u :
                index ? nand.factory_entries[index-1] : 0x7ced1770u;
        }
        break;
    case CLEAR_FACTORY:
        return false;
    case RESET_IRQ_MAX:
        out[0] = max_cycles;
        max_cycles = 0;
        break;
    case TELEMETRY: {
        uint32_t status = atomic_load_explicit(&ui_status,memory_order_relaxed);
        out[0] = status & 7u;
        out[1] = reported_length;
        out[2] = status >> 4;
        out[3] = reported_clips;
        out[4] = reported_rejections;
        out[5] = audio_errors;
        out[6] = max_cycles;
        out[7] = usb_errors + diagnostics.malformed;
        break;
    }
    case FLASH_LAYOUT:
        out[0] = REG32(0x4004804cu);
        out[1] = REG32(0x40048050u);
        out[2] = REG32(0x40020000u);
        out[3] = REG32(0x40020014u);
        out[4] = REG32(0x40048024u);
        out[5] = df_hardware_compatible();
        break;
    case STAGE_STATUS: {
        int bank = df_journal_current(&journal.log);
        unsigned v = journal.saved.a;
        out[0] = 1;
        out[1] = (unsigned)power_good | (storage_fault<<1) | (recovering<<2) |
                 (write_enabled<<3) | (journal.flash.qualified<<4) |
                 ((layout && layout->commissioned)<<5) | (factory_valid<<6) |
                 ((pages.length && pages.length<=CACHE_FRAMES)<<7);
        out[2] = audio_overruns;
        out[3] = atomic_load_explicit(&pages.underruns,memory_order_relaxed);
        out[4] = atomic_load_explicit(&pages.sent,memory_order_relaxed) - pages.done;
        out[5] = pages.produced - atomic_load_explicit(&pages.consumed,memory_order_relaxed);
        out[6] = pages.unsaved;
        out[7] = journal.read_retries;
        out[8] = pages.run_count[v];
        out[9] = pages.extra_count[v];
        out[10] = journal.phase;
        out[11] = journal.io;
        out[12] = bank+1;
        out[13] = bank<0 ? 0 : journal.log.banks[bank].sequence;
        out[14] = bank<0 ? 0 : (bank+1u)*DF_BANK_BYTES-journal.log.banks[bank].next;
        out[15] = pages.unreadable;
        break;
    }
    case NAND_WEAR:
        out[0] = nand.pcm_programs;
        out[1] = nand.pcm_programs_done;
        out[2] = nand.erase_commands;
        out[3] = nand.pcm_reads;
        out[4] = nand.raw_reads;
        out[5] = journal.flash.completed_programs;
        out[6] = journal.flash.completed_erases;
        out[7] = nand.erase_done;
        break;
    case NAND_INFO:
        if (!nand_id_present || n>1u) return false;
        for (unsigned i=0; i<8; ++i)
            out[i] = n ? detected_nand_gpio_id[i] : detected_nand_id[i];
        if (layout && layout->profile) {
            out[8] = layout->profile->blocks;
            out[9] = layout->profile->page_bytes;
            out[10] = layout->profile->spare_bytes;
            out[11] = layout->profile->ecc_bits;
        }
        out[12] = n ? nand_gpio_id_valid : write_enabled;
        out[13] = factory_valid;
        out[14] = nand.corrected;
        out[15] = nand.uncorrectable;
        break;
    default:
        return workshop_command(command,n,out);
    }
    return true;
}

static void watchdog(bool enable)
{
    REG16(0x4005200e) = 0xc520;
    REG16(0x4005200e) = 0xd928;
    REG16(0x40052000) = (REG16(0x40052000) & ~1u) | enable;
    if (enable) {
        REG16(0x40052008) = 0;
        REG16(0x4005200a) = 0;
    }
}

static RAMCODE __attribute__((noinline)) bool bootloader_erase_app(void)
{
    volatile uint8_t *ftfe = (volatile uint8_t *)(uintptr_t)0x40020000u;
    uint32_t i = 0;
    while (!(ftfe[0] & 0x80u))
        if (++i == 20000000u) return false;
    ftfe[0] = 0x70u;
    ftfe[7] = 0x09u;
    ftfe[6] = 0;
    ftfe[5] = 0x40u;
    ftfe[4] = 0;
    __asm volatile("dsb" ::: "memory");
    ftfe[0] = 0x80u;
    i = 0;
    while (!(ftfe[0] & 0x80u))
        if (++i == 20000000u) return false;
    __asm volatile("dsb" ::: "memory");
    return !(ftfe[0] & 0x71u) && REG32(0x4004u) == UINT32_MAX;
}

__attribute__((noreturn,used)) void ditto_start(void)
{
    watchdog(false);
    for (unsigned i = 0; i < 4; ++i) {
        REG32(0xe000e180u + i*4) = UINT32_MAX;
        REG32(0xe000e280u + i*4) = UINT32_MAX;
    }
    REG32(0xe000e010) = 0;
    uint32_t *image = _vectors_image;
    for (uint32_t *dst = _vectors; dst != _vectors_end;) *dst++ = *image++;
    image = _data_image;
    for (uint32_t *dst = _data; dst != _data_end;) *dst++ = *image++;
    for (uint32_t *dst = _bss; dst != _bss_end;) *dst++ = 0;
    REG32(0xe000ed08) = (uint32_t)(uintptr_t)_vectors;
    __asm volatile("dsb\nisb" ::: "memory");
    if (!clocks_init()) trap();
    gpio_init();
    power_good = supply_ready();
    if (!power_good) trap();
    relay_service(ticks(),false);
    while (relay_pulsing) relay_service(ticks(),false);
    ditto_custom_audio_initialize(&looper.audio);
    recovering = true;
    settings = latest_complete_record((const SavedLoop *)0x7c000,1024);
    diagnostics.execute = execute_command;
    REG32(0xe000edfc) |= 1u << 24;
    REG32(0xe0001004) = 0;
    REG32(0xe0001000) |= 1;
    usb_init();
    REG8(0xe000e400 + 73) = 0x80;
    REG32(0xe000e108) = 1u << 9;
    __asm volatile("cpsie i" ::: "memory");
    bool mounted = media_init();
    looper.input_latency = CODEC_LATENCY;
    looper.audio.wet_level_q31 = atomic_load_explicit(&gain,memory_order_relaxed);
    storage_fault = !mounted;
    recovering = mounted;
    pages.configuration_active = mounted && !pages.readonly && startup_minimum(&knob);
    pages.configuration_deadline = SAMPLE_RATE*3u;
    audio_init();
    REG8(0xe000e400 + 35) = 0x20;
    __asm volatile("cpsid i" ::: "memory");
    REG32(0xe000e104) = 1u << 3;
    watchdog(true);
    __asm volatile("cpsie i" ::: "memory");
    uint32_t last = ticks(), last_ui = last;
    uint32_t last_ui_mode = UINT32_MAX, last_path = UINT32_MAX;
    for (;;) {
        uint32_t now = ticks();
        if (relay_pulsing && now-relay_since >= 4u*BUS_KHZ)
            relay_service(now,relay_mode);
        uint32_t ui_mode = atomic_load_explicit(&ui_status,memory_order_relaxed) & 15u;
        uint32_t path = atomic_load_explicit(&test_path,memory_order_relaxed);
        if (!power_good || now-last_ui >= 25u*BUS_KHZ || ui_mode != last_ui_mode ||
            path != last_path ||
            atomic_load_explicit(&pages.led_pulse,memory_order_relaxed)) {
            last_ui = now;
            last_ui_mode = ui_mode;
            last_path = path;
            ui_service(now);
        }
        if (now - last >= BUS_KHZ) {
            last = now;
            adc_service();
            __asm volatile("cpsid i" ::: "memory");
            REG16(0x4005200c) = 0xa602;
            REG16(0x4005200c) = 0xb480;
            __asm volatile("cpsie i" ::: "memory");
        }
        midi_service();
        unsigned restarting = atomic_load_explicit(&restart_request,memory_order_acquire);
        if (restarting) {
            uint32_t elapsed = ticks()-bootloader_requested_at;
            if (!usb.configured || usb_asleep || bus_reset ||
                elapsed > 2000u*BUS_KHZ || !reboot_media_idle()) {
                atomic_store_explicit(&restart_request,0u,memory_order_release);
                continue;
            }
            if (tx_idle &&
                diagnostics.tx.read_position == diagnostics.tx.write_position &&
                elapsed >= 250u*BUS_KHZ) {
                watchdog(false);
                __asm volatile("cpsid i" ::: "memory");
                if (!reboot_media_idle()) {
                    atomic_store_explicit(&restart_request,0u,memory_order_release);
                    watchdog(true);
                    __asm volatile("cpsie i" ::: "memory");
                    continue;
                }
                if (restarting==2u && !bootloader_erase_app()) {
                    atomic_store_explicit(&restart_request,0u,memory_order_release);
                    watchdog(true);
                    __asm volatile("cpsie i" ::: "memory");
                    continue;
                }
                __asm volatile("dsb" ::: "memory");
                REG32(0xe000ed0cu) = 0x05fa0004u;
                for (;;) __asm volatile("nop");
            }
            continue;
        }
        if (mounted && !storage_fault && !test_path) {
            JournalPhase phase = journal_service(&journal,&pages,&looper,now);
            if (phase == JOURNAL_FAULT) {
                write_enabled = false;
                storage_fault = true;
                recovering = false;
            } else if (recovering && phase == JOURNAL_ONLINE && reader_ready(&pages) &&
                       (looper.transport.length || journal.warm_done) && power_good) {
                write_enabled = journal.flash.qualified && !pages.readonly;
                atomic_store_explicit(&recovering,false,memory_order_release);
            }
        }
    }
}
