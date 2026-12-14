#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum {
    DF_BASE = 0x10000000u,
    DF_BYTES = 512u*1024u,
    DF_SECTOR = 4096u,
    DF_BANK_BYTES = DF_BYTES/2u,
    DF_SECTORS = DF_BYTES/DF_SECTOR,
    DF_PHRASE = 8u,
    DF_RECORD_MAGIC = 0x44544633u,
    DF_COMMIT_MAGIC = 0x44544333u,
    DF_SNAPSHOT = 1u,
    DF_DELTA = 2u
};

typedef enum { DF_IDLE, DF_PROGRAMMING, DF_ERASING, DF_FAULT } DfOperation;

typedef struct {
    DfOperation operation;
    uint32_t address;
    uint32_t completed_programs, completed_erases;
    uint32_t error_status;
    uint16_t sector_erases[DF_SECTORS];
    bool (*supply_ok)(void *);
    bool (*media_safe)(void *, bool);
    void *supply_context;
    bool qualified;
} DittoFlexNvm;

#ifdef DITTO_OFFLINE
static uint8_t df_image[DF_BYTES];
static bool df_hardware_compatible(void) { return true; }
static bool df_ready(void) { return true; }
#else
#define DF_REG8(a) (*(volatile uint8_t *)(uintptr_t)(a))
#define DF_REG32(a) (*(volatile uint32_t *)(uintptr_t)(a))

static bool df_hardware_compatible(void)
{
    uint32_t fcfg1 = DF_REG32(0x4004804cu);
    uint32_t fcfg2 = DF_REG32(0x40048050u);
    uint32_t sdid = DF_REG32(0x40048024u);
    uint8_t fcnfg = DF_REG8(0x40020001u), fsec = DF_REG8(0x40020002u);
    return (sdid & 0xfff0u) == 0x5190u &&
           ((fcfg1 >> 8) & 15u) == 15u &&
           ((fcfg1 >> 16) & 15u) == 0u &&
           (fcnfg & 3u) == 2u &&
           ((fcfg1 >> 24) & 15u) == 11u &&
           ((fcfg1 >> 28) & 15u) == 11u &&
           ((fcfg2 >> 23) & 1u) == 0u &&
           (fsec == 0xfcu || fsec == 0xfeu) &&
           DF_REG8(0x40020017u) == 0xffu;
}

static bool df_ready(void) { return (DF_REG8(0x40020000u)&0x80u)!=0; }
#endif

#ifndef DITTO_FLEXNVM_ENABLE_MUTATIONS
#define DITTO_FLEXNVM_ENABLE_MUTATIONS 1
#endif

static bool df_prepare(DittoFlexNvm *df, bool verified_rww,
                       bool (*supply_ok)(void *),
                       bool (*media_safe)(void *, bool), void *context)
{
    if (!df || !supply_ok || !media_safe || !DITTO_FLEXNVM_ENABLE_MUTATIONS ||
        !verified_rww || !df_hardware_compatible() ||
        !df_ready()) return false;
    df->supply_ok = supply_ok;
    df->media_safe = media_safe;
    df->supply_context = context;
    df->qualified = true;
    return true;
}

static uintptr_t df_mapped_address(uint32_t offset)
{
#ifdef DITTO_OFFLINE
    return (uintptr_t)(df_image+offset);
#else
    return DF_BASE + offset;
#endif
}

static bool df_valid(uint32_t offset, uint32_t size)
{
    return offset <= DF_BYTES && size <= DF_BYTES-offset;
}

static bool df_read(uint32_t offset, uint8_t *out, uint32_t size)
{
    if (!out || !df_valid(offset,size)) return false;
    uintptr_t address = df_mapped_address(offset);
#ifndef DITTO_OFFLINE
    if (!((address | size) & 3u)) {
        const volatile uint32_t *source = (const volatile uint32_t *)address;
        for (uint32_t i=0; i<size; i+=4u) {
            uint32_t word = *source++;
            out[i] = (uint8_t)word;
            out[i+1u] = (uint8_t)(word>>8);
            out[i+2u] = (uint8_t)(word>>16);
            out[i+3u] = (uint8_t)(word>>24);
        }
        return true;
    }
#endif
    const volatile uint8_t *source = (const volatile uint8_t *)address;
    for (uint32_t i=0; i<size; ++i) out[i] = source[i];
    return true;
}

static bool df_blank(uint32_t offset, uint32_t size)
{
    if (!df_valid(offset,size)) return false;
    uintptr_t address = df_mapped_address(offset);
#ifndef DITTO_OFFLINE
    if (!((address | size) & 3u)) {
        const volatile uint32_t *source = (const volatile uint32_t *)address;
        for (uint32_t i=0; i<size/4u; ++i)
            if (source[i] != UINT32_MAX) return false;
        return true;
    }
#endif
    const volatile uint8_t *source = (const volatile uint8_t *)address;
    for (uint32_t i=0; i<size; ++i)
        if (source[i] != 0xffu) return false;
    return true;
}

#ifdef DITTO_OFFLINE
static void df_start_command(uint32_t offset, uint8_t command, const uint8_t *phrase)
{
    if (command==0x07u) {
        for (unsigned i=0; i<8; ++i) df_image[offset+i] &= phrase[i];
    } else for (unsigned i=0; i<DF_SECTOR; ++i) df_image[offset+i] = 255;
}
#else
static __attribute__((section(".ramcode"),noinline)) void df_start_command(uint32_t offset, uint8_t command, const uint8_t *phrase)
{
    uint32_t address = 0x800000u+offset;
    DF_REG8(0x40020000u) = 0x70u;
    DF_REG8(0x40020007u) = command;
    DF_REG8(0x40020006u) = (uint8_t)(address >> 16);
    DF_REG8(0x40020005u) = (uint8_t)(address >> 8);
    DF_REG8(0x40020004u) = (uint8_t)address;
    if (phrase) {
        DF_REG8(0x4002000bu) = phrase[3];
        DF_REG8(0x4002000au) = phrase[2];
        DF_REG8(0x40020009u) = phrase[1];
        DF_REG8(0x40020008u) = phrase[0];
        DF_REG8(0x4002000fu) = phrase[7];
        DF_REG8(0x4002000eu) = phrase[6];
        DF_REG8(0x4002000du) = phrase[5];
        DF_REG8(0x4002000cu) = phrase[4];
    }
    __asm volatile("dsb" ::: "memory");
    DF_REG8(0x40020000u) = 0x80u;
}

#endif

static bool df_program(DittoFlexNvm *df, uint32_t offset, const uint8_t data[8])
{
    if (!df || !df->qualified || !df->supply_ok ||
        !df->supply_ok(df->supply_context) || !data || df->operation != DF_IDLE ||
        (offset & 7u) || !df_valid(offset,8u) ||
        !df_ready() ||
        !df_hardware_compatible() || !df_blank(offset,8u)) return false;
    df->address = offset;
    df->operation = DF_PROGRAMMING;
    df_start_command(offset,0x07u,data);
    return true;
}

static bool df_erase(DittoFlexNvm *df, uint32_t offset)
{
    if (!df || !df->qualified || !df->supply_ok ||
        !df->supply_ok(df->supply_context) || df->operation != DF_IDLE ||
        (offset & (DF_SECTOR-1u)) || !df_valid(offset,DF_SECTOR) ||
        !df_ready() || !df_hardware_compatible()) return false;
    df->address = offset;
    df->operation = DF_ERASING;
    df_start_command(offset,0x09u,NULL);
    return true;
}

static int df_poll(DittoFlexNvm *df)
{
    if (!df || df->operation == DF_FAULT) return -1;
    if (df->operation == DF_IDLE) return 1;
#ifndef DITTO_OFFLINE
    uint8_t status = DF_REG8(0x40020000u);
    if (!(status & 0x80u)) return 0;
    if (status & 0x71u) {
        df->error_status = status;
        df->operation = DF_FAULT;
        return -1;
    }
#endif
    if (df->operation == DF_PROGRAMMING) ++df->completed_programs;
    else {
        if (df->sector_erases[df->address/DF_SECTOR] != UINT16_MAX)
            ++df->sector_erases[df->address/DF_SECTOR];
        ++df->completed_erases;
    }
    df->operation = DF_IDLE;
    return 1;
}

typedef struct {
    uint32_t next, sequence;
    bool valid, damaged;
} DittoFlashBank;

typedef bool (*DittoFlashSource)(void *, uint32_t, uint8_t *, unsigned);
typedef bool (*DittoFlashStable)(void *);
typedef bool (*DittoFlashConsume)(void *, uint32_t, uint32_t, uint32_t,
                                  const uint8_t *, unsigned, bool);

typedef enum {
    DF_READY, DF_RECLAIM, DF_HEADER, DF_PAYLOAD, DF_COMMIT, DF_FAILED
} DittoFlashStage;

typedef struct {
    DittoFlexNvm *device;
    DittoFlashBank banks[2];
    DittoFlashStage stage;
    DittoFlashSource source;
    DittoFlashStable stable;
    void *context;
    uint32_t sequence, kind, length, checksum;
    uint32_t cursor, sector, sector_end, record_start;
    uint8_t header[16];
    unsigned target, commission_sector;
    bool pending, blank_qualified, commission_failed;
} DittoFlashJournal;

static uint32_t df_get32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void df_put32(uint8_t *p, uint32_t value)
{
    for (unsigned i=0; i<4; ++i) p[i] = (uint8_t)(value >> (i*8));
}

static uint32_t df_crc(uint32_t crc, const uint8_t *data, unsigned length)
{
    static const uint32_t nibble[16] = {
        0x00000000u,0x1db71064u,0x3b6e20c8u,0x26d930acu,
        0x76dc4190u,0x6b6b51f4u,0x4db26158u,0x5005713cu,
        0xedb88320u,0xf00f9344u,0xd6d6a3e8u,0xcb61b38cu,
        0x9b64c2b0u,0x86d3d2d4u,0xa00ae278u,0xbdbdf21cu
    };
    for (unsigned i=0; i<length; ++i) {
        crc ^= data[i];
        crc = (crc >> 4) ^ nibble[crc & 15u];
        crc = (crc >> 4) ^ nibble[crc & 15u];
    }
    return crc;
}

static bool df_header_valid(const uint8_t h[16])
{
    return df_get32(h) == DF_RECORD_MAGIC && df_get32(h+4) != 0 &&
        (df_get32(h+8) == DF_SNAPSHOT || df_get32(h+8) == DF_DELTA);
}

static DittoFlashBank df_scan_bank(unsigned bank)
{
    DittoFlashBank result = {0};
    if (bank > 1) return result;
    uint32_t first = bank*DF_BANK_BYTES, next = first;
    bool have_snapshot = false;
    while (next <= first+DF_BANK_BYTES-8u) {
        if (df_blank(next,8u)) {
            result.next = next;
            result.damaged = false;
            return result;
        }
        if (next > first+DF_BANK_BYTES-24u) break;
        uint8_t h[16];
        if (!df_read(next,h,16u)) break;
        uint32_t sequence = df_get32(h+4), kind = df_get32(h+8);
        uint32_t length = df_get32(h+12);
        uint32_t available = first+DF_BANK_BYTES-next-24u;
        if (!df_header_valid(h) ||
            (have_snapshot ? kind != DF_DELTA ||
                sequence != result.sequence+1u || sequence == 0 :
                kind != DF_SNAPSHOT) ||
            length > available || ((length+7u)&~7u) > available) break;
        uint32_t crc = df_crc(UINT32_MAX,h,16u);
        uint32_t payload = next+16u;
        uint8_t chunk[32];
        for (uint32_t i=0; i<length;) {
            unsigned count = length-i < sizeof(chunk) ? length-i : sizeof(chunk);
            if (!df_read(payload+i,chunk,count)) return result;
            crc = df_crc(crc,chunk,count);
            i += count;
        }
        uint8_t footer[8];
        uint32_t aligned = (length+7u)&~7u;
        if (!df_read(payload+aligned,footer,8u) ||
            df_get32(footer) != ~crc ||
            df_get32(footer+4) != DF_COMMIT_MAGIC) break;
        have_snapshot = true;
        result.valid = true;
        result.sequence = sequence;
        next = payload+aligned+8u;
    }
    result.next = next;
    // At a sector boundary the next append can reclaim the entire stale sector.
    result.damaged = next < first+DF_BANK_BYTES && (!have_snapshot || next%DF_SECTOR);
    return result;
}

static bool df_journal_open(DittoFlashJournal *j, DittoFlexNvm *device)
{
    if (!j || !device || device->operation != DF_IDLE ||
        !df_ready() ||
        !df_hardware_compatible()) return false;
    j->device = device;
    j->banks[0] = df_scan_bank(0);
    j->banks[1] = df_scan_bank(1);
    j->commission_sector = 0;
    j->blank_qualified = false;
    j->commission_failed = false;
    j->stage = DF_READY;
    return true;
}

static int df_journal_commission_step(DittoFlashJournal *j)
{
    if (!j || !j->device || j->device->operation != DF_IDLE ||
        j->stage != DF_READY || j->commission_failed) return -1;
    if (j->banks[0].valid || j->banks[1].valid || j->blank_qualified) return 1;
    if (!j->device->media_safe ||
        !j->device->media_safe(j->device->supply_context,false)) return 0;
    uint32_t offset = j->commission_sector*DF_SECTOR;
    if (!df_blank(offset,DF_SECTOR)) {
        j->commission_failed = true;
        return -1;
    }
    if (++j->commission_sector == DF_SECTORS) {
        j->blank_qualified = true;
        return 1;
    }
    return 0;
}

static int df_journal_current(const DittoFlashJournal *j)
{
    if (j->banks[0].valid && j->banks[1].valid)
        return (int32_t)(j->banks[1].sequence-j->banks[0].sequence) > 0 ? 1 : 0;
    if (j->banks[0].valid) return 0;
    if (j->banks[1].valid) return 1;
    return -1;
}

static bool df_journal_replay(const DittoFlashJournal *j, DittoFlashConsume consume,
                              void *context)
{
    if (!j || !consume || !j->device || j->device->operation != DF_IDLE) return false;
    int bank = df_journal_current(j);
    if (bank < 0) return false;
    uint32_t offset = (unsigned)bank*DF_BANK_BYTES;
    uint32_t end = j->banks[bank].next;
    if (end <= offset || end > offset+DF_BANK_BYTES || (end & 7u)) return false;
    uint32_t last_sequence = 0;
    while (offset < end) {
        uint8_t h[16], data[8];
        if (end-offset < 24u || !df_read(offset,h,16u) || !df_header_valid(h)) return false;
        uint32_t length = df_get32(h+12);
        uint32_t sequence = df_get32(h+4), kind = df_get32(h+8);
        if (length > end-offset-24u ||
            (last_sequence ? kind != DF_DELTA || sequence != last_sequence+1u :
             kind != DF_SNAPSHOT)) return false;
        last_sequence = sequence;
        uint32_t payload = offset+16u;
        uint32_t cursor = 0;
        if (!consume(context,kind,sequence,0,NULL,length,true)) return false;
        while (cursor < length) {
            unsigned count = length-cursor < 8u ? length-cursor : 8u;
            if (!df_read(payload+cursor,data,count) ||
                !consume(context,kind,sequence,cursor,data,count,false)) return false;
            cursor += count;
        }
        offset = payload+((length+7u)&~7u)+8u;
    }
    return offset == end && last_sequence == j->banks[bank].sequence;
}

static bool df_journal_begin(DittoFlashJournal *j, uint32_t kind, uint32_t length,
                             DittoFlashSource source, DittoFlashStable stable,
                             void *context)
{
    if (length > DF_BANK_BYTES-24u) return false;
    uint32_t needed = 16u+((length+7u)&~7u)+8u;
    if (!j || !j->device || !j->device->qualified ||
        j->device->operation != DF_IDLE || (!source && length) ||
        !stable || !stable(context) ||
        j->stage != DF_READY || (kind != DF_SNAPSHOT && kind != DF_DELTA) ||
        needed > DF_BANK_BYTES) return false;
    int active = df_journal_current(j);
    if (active < 0 && !j->blank_qualified) return false;
    if (kind == DF_DELTA && (active < 0 || j->banks[active].damaged ||
        j->banks[active].next > ((unsigned)active+1u)*DF_BANK_BYTES ||
        needed > ((unsigned)active+1u)*DF_BANK_BYTES-j->banks[active].next))
        return false;
    uint32_t sequence = active < 0 ? 1u : j->banks[active].sequence+1u;
    if (!sequence) return false;
    j->kind = kind;
    j->target = kind == DF_SNAPSHOT ?
        (active < 0 ? (unsigned)j->banks[0].damaged : (unsigned)(active^1)) :
        (unsigned)active;
    j->record_start = kind == DF_SNAPSHOT ? j->target*DF_BANK_BYTES : j->banks[j->target].next;
    if (kind == DF_SNAPSHOT) {
        j->banks[j->target].valid = false;
        j->banks[j->target].damaged = true;
    }
    j->sequence = sequence;
    j->length = length;
    j->source = source;
    j->stable = stable;
    j->context = context;
    df_put32(j->header,DF_RECORD_MAGIC);
    df_put32(j->header+4,j->sequence);
    df_put32(j->header+8,j->kind);
    df_put32(j->header+12,j->length);
    j->checksum = df_crc(UINT32_MAX,j->header,16u);
    j->cursor = 0;
    // A partial first sector contains the previous commit. Never erase it.
    j->sector = (j->record_start+DF_SECTOR-1u)/DF_SECTOR;
    uint32_t end = j->record_start+needed;
    j->sector_end = (end+DF_SECTOR-1u)/DF_SECTOR;
    if (end < (j->target+1u)*DF_BANK_BYTES && !(end % DF_SECTOR) &&
        !df_blank(end,DF_PHRASE)) ++j->sector_end;
    if (j->blank_qualified) {
        j->blank_qualified = false;
        j->sector = j->sector_end;
    }
    j->pending = false;
    j->stage = j->sector<j->sector_end ? DF_RECLAIM : DF_HEADER;
    return true;
}

static int df_journal_service(DittoFlashJournal *j)
{
    if (!j || !j->device || j->stage == DF_FAILED) return -1;
    if (j->stage == DF_READY) return 1;
    if (j->pending) {
        int result = df_poll(j->device);
        if (result < 0) return j->stage = DF_FAILED, -1;
        if (!result) return 0;
        j->pending = false;
        if (j->stage == DF_RECLAIM) ++j->sector;
        else if (j->stage == DF_HEADER) j->cursor += 8u;
        else if (j->stage == DF_PAYLOAD) j->cursor += 8u;
        else if (j->stage == DF_COMMIT) {
            j->banks[j->target].valid = true;
            j->banks[j->target].damaged = false;
            j->banks[j->target].sequence = j->sequence;
            j->banks[j->target].next = j->record_start+16u+
                ((j->length+7u)&~7u)+8u;
            j->stage = DF_READY;
            return 1;
        }
    }
    if (!j->stable(j->context)) return j->stage = DF_FAILED, -1;
    if (!j->device->media_safe ||
        !j->device->media_safe(j->device->supply_context,
            j->stage == DF_RECLAIM)) return 0;
    if (j->stage == DF_RECLAIM) {
        if (j->sector < j->sector_end && df_blank(j->sector*DF_SECTOR,DF_SECTOR)) {
            ++j->sector;
            return 0;
        }
        if (j->sector == j->sector_end) j->stage = DF_HEADER;
        else {
            if (!df_erase(j->device,j->sector*DF_SECTOR))
                return j->stage = DF_FAILED, -1;
            j->pending = true;
            return 0;
        }
    }
    if (j->stage == DF_HEADER) {
        if (j->cursor == 16u) j->stage = DF_PAYLOAD, j->cursor = 0;
        else {
            if (!df_program(j->device,j->record_start+j->cursor,j->header+j->cursor))
                return j->stage = DF_FAILED, -1;
            j->pending = true;
            return 0;
        }
    }
    if (j->stage == DF_PAYLOAD) {
        if (j->cursor >= ((j->length+7u)&~7u)) {
            j->stage = DF_COMMIT;
        } else {
            uint8_t data[8] = {0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff};
            unsigned count = j->length-j->cursor < 8u ? j->length-j->cursor : 8u;
            if (!j->source(j->context,j->cursor,data,count))
                return j->stage = DF_FAILED, -1;
            j->checksum = df_crc(j->checksum,data,count);
            bool erased = true;
            for (unsigned i=0; i<8; ++i)
                if (data[i] != 0xffu) erased = false;
            if (erased) {
                if (!df_blank(j->record_start+16u+j->cursor,8u))
                    return j->stage = DF_FAILED, -1;
                j->cursor += 8u;
                return 0;
            }
            if (!df_program(j->device,j->record_start+16u+j->cursor,data))
                return j->stage = DF_FAILED, -1;
            j->pending = true;
            return 0;
        }
    }
    if (j->stage == DF_COMMIT) {
        uint8_t marker[8];
        df_put32(marker,~j->checksum);
        df_put32(marker+4,DF_COMMIT_MAGIC);
        if (!df_program(j->device,j->record_start+16u+
                        ((j->length+7u)&~7u),marker))
            return j->stage = DF_FAILED, -1;
        j->pending = true;
        return 0;
    }
    return 0;
}
