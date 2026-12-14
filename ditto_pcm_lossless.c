#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum {
    DITTO_PCM_GROUP_FRAMES = 2048,
    DITTO_PCM_PAGE_BYTES = 2048,
    DITTO_PCM_CODEC_VERSION = 2,
    DITTO_PCM_RAW32 = 0,
    DITTO_PCM_CONSTANT = 1,
    DITTO_PCM_DELTA0 = 2,
    DITTO_PCM_DELTA1 = 3,
    DITTO_PCM_DELTA2 = 4,
    DITTO_PCM_ALIGNED24 = 5,
    DITTO_PCM_SIGNED24 = 6
};

typedef struct {
    uint32_t seed0, seed1;
    uint16_t frames, bytes;
    uint8_t mode, bits, pages, version;
} DittoPcmEncoding;

_Static_assert(sizeof(DittoPcmEncoding) == 16, "PCM descriptor size");

bool ditto_pcm_plan(const int32_t *src, unsigned frames, DittoPcmEncoding *desc)
{
    if (!src || !desc || !frames || frames > DITTO_PCM_GROUP_FRAMES) return false;

    if (frames <= DITTO_PCM_PAGE_BYTES/4u) {
        uint32_t first = (uint32_t)src[0];
        uint32_t step = frames > 1u ? (uint32_t)src[1]-first : 0u;
        uint32_t expected = first+step;
        unsigned i=frames==1u ? 1u : 2u;
        while (i<frames && (expected += step)==(uint32_t)src[i]) ++i;
        if (i==frames && !step) {
            *desc = (DittoPcmEncoding){first,0,frames,0,DITTO_PCM_CONSTANT,0,0,
                                       DITTO_PCM_CODEC_VERSION};
            return true;
        }
        if (i==frames && frames>2u) {
            *desc = (DittoPcmEncoding){first,(uint32_t)src[1],frames,0,
                                       DITTO_PCM_DELTA2,0,0,DITTO_PCM_CODEC_VERSION};
            return true;
        }
        *desc = (DittoPcmEncoding){0,0,frames,frames*4u,DITTO_PCM_RAW32,32,1,
                                   DITTO_PCM_CODEC_VERSION};
        return true;
    }

    unsigned bytes = frames*4u;
    unsigned pages = (bytes+DITTO_PCM_PAGE_BYTES-1u)/DITTO_PCM_PAGE_BYTES;
    unsigned mode = DITTO_PCM_RAW32, bits = 32;
    uint32_t seed0 = 0, seed1 = 0;
    uint32_t first = (uint32_t)src[0], prev = first, diff = 0;
    uint32_t spread = 0, low = 0, combined[3] = {0};
    unsigned i = 0, end = frames>32u ? 32u : frames;
    for (;;) {
        while (i<end) {
            uint32_t x = (uint32_t)src[i];
            uint32_t d = x-prev, dd = d-diff;
            low |= x;
            spread |= x^first;
            combined[0] |= (x<<1) ^ (0u-(x>>31));
            combined[1] |= (d<<1) ^ (0u-(d>>31));
            if (i>1) combined[2] |= (dd<<1) ^ (0u-(dd>>31));
            prev = x;
            diff = d;
            ++i;
        }
        if (end==frames) break;
        // Even 2046 residuals of 25 bits exceed three physical 2 KiB pages.
        unsigned target = (pages-1u)*DITTO_PCM_PAGE_BYTES;
        if (spread && (frames*3u>target || ((low&255u) && (combined[0]>>24)))) {
            bool possible = false;
            for (unsigned order=0; order<=2u; ++order) {
                unsigned width = combined[order] ? 32u-__builtin_clz(combined[order]) : 0u;
                if ((frames-order)*width <= target*8u) {
                    possible = true;
                    break;
                }
            }
            if (!possible) {
                *desc = (DittoPcmEncoding){0,0,frames,bytes,DITTO_PCM_RAW32,32,pages,
                                             DITTO_PCM_CODEC_VERSION};
                return true;
            }
        }
        end = frames;
    }
    if (!spread) {
        mode = DITTO_PCM_CONSTANT;
        bits = bytes = pages = 0;
        seed0 = first;
    } else {
        if ((!(low & 255u) || combined[0] < (1u<<24)) &&
            (frames*3u+2047u)/2048u < pages) {
            mode = !(low & 255u) ? DITTO_PCM_ALIGNED24 : DITTO_PCM_SIGNED24;
            bits = 24;
            bytes = frames*3u;
            pages = (bytes+2047u)/2048u;
        }
        for (unsigned order=0; order<=2 && order<frames; ++order) {
            unsigned width = combined[order] ? 32u-__builtin_clz(combined[order]) : 0u;
            unsigned size = ((frames-order)*width+7u)/8u;
            unsigned count = (size+2047u)/2048u;
            if (count < pages) {
                mode = DITTO_PCM_DELTA0+order;
                bits = width;
                bytes = size;
                pages = count;
                seed0 = order ? first : 0;
                seed1 = order == 2 ? (uint32_t)src[1] : 0;
            }
        }
    }
    *desc = (DittoPcmEncoding){ seed0,seed1,(uint16_t)frames,(uint16_t)bytes,
                               (uint8_t)mode,(uint8_t)bits,(uint8_t)pages,
                               DITTO_PCM_CODEC_VERSION };
    return true;
}

bool ditto_pcm_encode(const int32_t *src, unsigned frames, uint8_t *dst,
                      size_t capacity, DittoPcmEncoding *desc)
{
    if (!ditto_pcm_plan(src,frames,desc) || (desc->pages && !dst))
        return false;
    unsigned bytes = desc->bytes, pages = desc->pages, mode = desc->mode;
    unsigned bits = desc->bits;
    uint32_t seed0 = desc->seed0, seed1 = desc->seed1;
    if (capacity < pages * DITTO_PCM_PAGE_BYTES) return false;
    if (mode == DITTO_PCM_SIGNED24) {
        for (unsigned k=0; k<frames; ++k) {
            int32_t sample = src[k];
            if (sample < -8388608 || sample > 8388607) return false;
            dst[3*k] = (uint8_t)sample;
            dst[3*k+1] = (uint8_t)((uint32_t)sample >> 8);
            dst[3*k+2] = (uint8_t)((uint32_t)sample >> 16);
        }
    } else if (mode == DITTO_PCM_ALIGNED24) {
        for (unsigned k=0; k<frames; ++k) {
            uint32_t sample = (uint32_t)src[k];
            if (sample & 255u) return false;
            dst[3*k] = (uint8_t)(sample >> 8);
            dst[3*k+1] = (uint8_t)(sample >> 16);
            dst[3*k+2] = (uint8_t)(sample >> 24);
        }
    } else if (mode == DITTO_PCM_RAW32) {
        for (unsigned k = 0; k < frames; ++k) {
            uint32_t sample = (uint32_t)src[k];
            dst[4*k] = (uint8_t)sample;
            dst[4*k+1] = (uint8_t)(sample >> 8);
            dst[4*k+2] = (uint8_t)(sample >> 16);
            dst[4*k+3] = (uint8_t)(sample >> 24);
        }
    } else if (mode != DITTO_PCM_CONSTANT) {
        unsigned order = mode - DITTO_PCM_DELTA0, written = 0, available = 0;
        uint64_t pending = 0;
        uint32_t prev0 = order == 2 ? seed0 : 0, prev1 = order ?
                         (order == 2 ? seed1 : seed0) : 0;
        for (unsigned k = order; k < frames; ++k) {
            uint32_t sample = (uint32_t)src[k];
            uint32_t predict = order == 2 ? (prev1 << 1) - prev0 :
                               order == 1 ? prev1 : 0;
            uint32_t delta = sample - predict;
            uint32_t value = (delta << 1) ^ (0u - (delta >> 31));
            if (bits < 32 && (value >> bits)) return false;
            pending |= (uint64_t)value << available;
            available += bits;
            while (available >= 8) {
                dst[written++] = (uint8_t)pending;
                pending >>= 8;
                available -= 8;
            }
            prev0 = prev1;
            prev1 = sample;
        }
        if (available) dst[written++] = (uint8_t)pending;
        if (written != bytes) return false;
    }
    for (unsigned k = bytes; k < pages * DITTO_PCM_PAGE_BYTES; ++k) dst[k] = 0xff;
    return true;
}

bool ditto_pcm_decode(const uint8_t *src, size_t capacity, const DittoPcmEncoding *desc,
                      int32_t *dst, unsigned destination_frames)
{
    if (!desc || !dst || (desc->bytes && !src) ||
        desc->version != DITTO_PCM_CODEC_VERSION ||
        !desc->frames || desc->frames > DITTO_PCM_GROUP_FRAMES ||
        destination_frames < desc->frames || desc->pages > 4 ||
        capacity < (size_t)desc->pages * DITTO_PCM_PAGE_BYTES) return false;
    unsigned frames = desc->frames;
    if (desc->mode == DITTO_PCM_CONSTANT) {
        if (desc->pages || desc->bytes || desc->bits) return false;
        for (unsigned k = 0; k < frames; ++k) dst[k] = (int32_t)desc->seed0;
        return true;
    }
    if (desc->mode == DITTO_PCM_RAW32) {
        if (desc->bits != 32 || desc->bytes != frames*4u ||
            desc->pages != (desc->bytes+DITTO_PCM_PAGE_BYTES-1u)/DITTO_PCM_PAGE_BYTES)
            return false;
        for (unsigned k = 0; k < frames; ++k) {
            uint32_t sample = (uint32_t)src[4*k] | ((uint32_t)src[4*k+1] << 8) |
                ((uint32_t)src[4*k+2] << 16) | ((uint32_t)src[4*k+3] << 24);
            dst[k] = (int32_t)sample;
        }
        return true;
    }
    if (desc->mode == DITTO_PCM_SIGNED24) {
        if (desc->bits != 24u || desc->bytes != frames*3u ||
            desc->pages != (desc->bytes+2047u)/2048u) return false;
        for (unsigned k=0; k<frames; ++k) {
            uint32_t value = (uint32_t)src[3*k] |
                ((uint32_t)src[3*k+1] << 8) |
                ((uint32_t)src[3*k+2] << 16);
            dst[k] = (int32_t)(value | ((value & 0x800000u) ? 0xff000000u : 0u));
        }
        return true;
    }
    if (desc->mode == DITTO_PCM_ALIGNED24) {
        if (desc->bits != 24u || desc->bytes != frames*3u ||
            desc->pages != (desc->bytes+DITTO_PCM_PAGE_BYTES-1u)/DITTO_PCM_PAGE_BYTES)
            return false;
        for (unsigned k=0; k<frames; ++k) {
            uint32_t sample = ((uint32_t)src[3*k] << 8) |
                ((uint32_t)src[3*k+1] << 16) | ((uint32_t)src[3*k+2] << 24);
            dst[k] = (int32_t)sample;
        }
        return true;
    }
    if (desc->mode < DITTO_PCM_DELTA0 || desc->mode > DITTO_PCM_DELTA2 ||
        desc->bits > 32) return false;
    unsigned order = desc->mode - DITTO_PCM_DELTA0, bits = desc->bits;
    if (frames <= order || desc->bytes != ((frames-order)*bits+7u)/8u ||
        desc->pages != (desc->bytes+DITTO_PCM_PAGE_BYTES-1u)/DITTO_PCM_PAGE_BYTES)
        return false;
    uint32_t prev0 = order == 2 ? desc->seed0 : 0;
    uint32_t prev1 = order ? (order == 2 ? desc->seed1 : desc->seed0) : 0;
    if (order) dst[0] = (int32_t)desc->seed0;
    if (order == 2) dst[1] = (int32_t)desc->seed1;
    uint64_t pending = 0;
    unsigned available = 0, consumed = 0;
    for (unsigned k = order; k < frames; ++k) {
        while (available < bits) {
            if (consumed == desc->bytes) return false;
            pending |= (uint64_t)src[consumed++] << available;
            available += 8;
        }
        uint32_t value = bits == 32 ? (uint32_t)pending :
                         (uint32_t)pending & ((1u << bits)-1u);
        pending >>= bits;
        available -= bits;
        uint32_t delta = (value >> 1) ^ (0u - (value & 1u));
        uint32_t predict = order == 2 ? (prev1 << 1) - prev0 :
                           order == 1 ? prev1 : 0;
        uint32_t sample = predict + delta;
        dst[k] = (int32_t)sample;
        prev0 = prev1;
        prev1 = sample;
    }
    return consumed == desc->bytes;
}

// A predictor may carry its initial samples in already paid-for NAND space.
static unsigned inline_seed_bytes(const DittoPcmEncoding *f)
{
    if (f->mode!=DITTO_PCM_DELTA1 && f->mode!=DITTO_PCM_DELTA2) return 0;
    unsigned n = (f->mode-DITTO_PCM_DELTA0)*4u;
    return f->bytes+n<=f->pages*DITTO_PCM_PAGE_BYTES ? n : 0;
}

typedef struct {
    const int32_t *source;
    DittoPcmEncoding format;
    uint64_t pending;
    uint32_t prev0, prev1;
    uint16_t frame, bytes;
    uint8_t available, page, seed_bytes;
} DittoPcmStreamWriter;

typedef struct {
    DittoPcmEncoding format;
    uint64_t pending;
    uint32_t prev0, prev1;
    uint16_t frame, bytes;
    uint8_t available;
} DittoPcmStreamReader;

static bool ditto_pcm_format_valid(const DittoPcmEncoding *format)
{
    if (!format || format->version != DITTO_PCM_CODEC_VERSION ||
        !format->frames || format->frames > DITTO_PCM_GROUP_FRAMES ||
        format->mode > DITTO_PCM_SIGNED24 || format->bits > 32 ||
        format->pages > 4) return false;
    unsigned order = format->mode >= DITTO_PCM_DELTA0 &&
                     format->mode <= DITTO_PCM_DELTA2 ?
                     format->mode-DITTO_PCM_DELTA0 : 0;
    if (format->mode >= DITTO_PCM_DELTA0 &&
        format->mode <= DITTO_PCM_DELTA2 && format->frames <= order) return false;
    unsigned bytes = format->mode == DITTO_PCM_RAW32 ? format->frames*4u :
                     format->mode == DITTO_PCM_ALIGNED24 ||
                     format->mode == DITTO_PCM_SIGNED24 ? format->frames*3u :
                     format->mode == DITTO_PCM_CONSTANT ? 0u :
                     ((format->frames-order)*format->bits+7u)/8u;
    if (format->bytes != bytes ||
        format->pages != (bytes+DITTO_PCM_PAGE_BYTES-1u)/DITTO_PCM_PAGE_BYTES ||
        (format->mode == DITTO_PCM_RAW32 && format->bits != 32u) ||
        ((format->mode == DITTO_PCM_ALIGNED24 ||
          format->mode == DITTO_PCM_SIGNED24) && format->bits != 24u) ||
        (format->mode == DITTO_PCM_CONSTANT && format->bits)) return false;
    return true;
}

bool ditto_pcm_stream_writer_init_planned(DittoPcmStreamWriter *writer,
                const int32_t *src, const DittoPcmEncoding *format)
{
    if (!writer || !src || !ditto_pcm_format_valid(format))
        return false;
    writer->format = *format;
    unsigned mode = writer->format.mode;
    unsigned order = mode >= DITTO_PCM_DELTA0 && mode <= DITTO_PCM_DELTA2 ?
                     mode-DITTO_PCM_DELTA0 : 0;
    writer->source = src;
    writer->pending = 0;
    writer->prev0 = order == 2 ? writer->format.seed0 : 0;
    writer->prev1 = order == 2 ? writer->format.seed1 :
                    order == 1 ? writer->format.seed0 : 0;
    writer->frame = (uint16_t)order;
    writer->bytes = 0;
    writer->available = writer->page = writer->seed_bytes = 0;
    return true;
}

bool ditto_pcm_stream_writer_init(DittoPcmStreamWriter *writer,
                                  const int32_t *src, unsigned frames)
{
    DittoPcmEncoding format;
    return ditto_pcm_plan(src,frames,&format) &&
        ditto_pcm_stream_writer_init_planned(writer,src,&format);
}

bool ditto_pcm_stream_writer_page(DittoPcmStreamWriter *restrict writer,
                                  uint8_t page[restrict DITTO_PCM_PAGE_BYTES])
{
    if (!writer || !page || writer->page >= writer->format.pages) return false;
    unsigned mode = writer->format.mode;
    if (mode == DITTO_PCM_RAW32) {
        unsigned start = writer->frame;
        unsigned length = writer->format.frames-start;
        if (length > DITTO_PCM_PAGE_BYTES/4u) length = DITTO_PCM_PAGE_BYTES/4u;
#if __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
        __builtin_memcpy(page,writer->source+start,length*sizeof(*writer->source));
#else
        for (unsigned k=0; k<length; ++k) {
            uint32_t sample = __builtin_bswap32((uint32_t)writer->source[start+k]);
            __builtin_memcpy(page+4u*k,&sample,4u);
        }
#endif
        if (length < DITTO_PCM_PAGE_BYTES/4u)
            __builtin_memset(page+length*4u,0xffu,DITTO_PCM_PAGE_BYTES-length*4u);
        writer->frame += length;
        writer->bytes += length*4u;
        ++writer->page;
        return writer->page != writer->format.pages ||
            (writer->bytes == writer->format.bytes &&
             writer->frame == writer->format.frames);
    }
    if (mode == DITTO_PCM_ALIGNED24 || mode == DITTO_PCM_SIGNED24) {
        unsigned offset = 0;
        while (writer->available && offset < DITTO_PCM_PAGE_BYTES) {
            page[offset++] = (uint8_t)writer->pending;
            writer->pending >>= 8;
            writer->available -= 8u;
            ++writer->bytes;
        }
        while (offset + 3u <= DITTO_PCM_PAGE_BYTES &&
               writer->frame < writer->format.frames) {
            uint32_t sample = (uint32_t)writer->source[writer->frame];
            if (mode == DITTO_PCM_ALIGNED24 && (sample & 255u)) return false;
            if (mode == DITTO_PCM_SIGNED24 &&
                ((int32_t)sample < -8388608 || (int32_t)sample > 8388607))
                return false;
            uint32_t value = mode == DITTO_PCM_ALIGNED24 ? sample >> 8 :
                             sample & 0xffffffu;
            page[offset++] = (uint8_t)value;
            page[offset++] = (uint8_t)(value >> 8);
            page[offset++] = (uint8_t)(value >> 16);
            ++writer->frame;
            writer->bytes += 3u;
        }
        if (offset < DITTO_PCM_PAGE_BYTES &&
            writer->frame < writer->format.frames) {
            uint32_t sample = (uint32_t)writer->source[writer->frame];
            if (mode == DITTO_PCM_ALIGNED24 && (sample & 255u)) return false;
            if (mode == DITTO_PCM_SIGNED24 &&
                ((int32_t)sample < -8388608 || (int32_t)sample > 8388607))
                return false;
            writer->pending = mode == DITTO_PCM_ALIGNED24 ? sample >> 8 :
                              sample & 0xffffffu;
            writer->available = 24u;
            ++writer->frame;
            while (writer->available && offset < DITTO_PCM_PAGE_BYTES) {
                page[offset++] = (uint8_t)writer->pending;
                writer->pending >>= 8;
                writer->available -= 8u;
                ++writer->bytes;
            }
        }
        if (offset < DITTO_PCM_PAGE_BYTES)
            __builtin_memset(page+offset,0xffu,DITTO_PCM_PAGE_BYTES-offset);
        ++writer->page;
        return writer->page != writer->format.pages ||
            (writer->bytes == writer->format.bytes &&
             writer->frame == writer->format.frames && !writer->available);
    }
    unsigned bits = writer->format.bits;
    unsigned order = mode-DITTO_PCM_DELTA0;
    unsigned prefix = writer->page ? 0u : writer->seed_bytes;
    for (unsigned i=0; i<prefix; ++i) {
        uint32_t seed = i<4 ? writer->format.seed0 : writer->format.seed1;
        page[i] = (uint8_t)(seed>>(8u*(i&3u)));
    }
    for (unsigned i=prefix; i<DITTO_PCM_PAGE_BYTES; ++i) {
        if (writer->bytes == writer->format.bytes) {
            __builtin_memset(page+i,0xffu,DITTO_PCM_PAGE_BYTES-i);
            break;
        }
        while (writer->available < 8u && writer->frame < writer->format.frames) {
            uint32_t sample = (uint32_t)writer->source[writer->frame++];
            uint32_t predict = order == 2 ? (writer->prev1 << 1)-writer->prev0 :
                               order == 1 ? writer->prev1 : 0;
            uint32_t delta = sample-predict;
            uint32_t value = (delta << 1) ^ (0u-(delta >> 31));
            writer->prev0 = writer->prev1;
            writer->prev1 = sample;
            if (bits < 32u && (value >> bits)) return false;
            writer->pending |= (uint64_t)value << writer->available;
            writer->available += bits;
        }
        if (!writer->available) return false;
        page[i] = (uint8_t)writer->pending;
        if (writer->available >= 8u) {
            writer->pending >>= 8;
            writer->available -= 8u;
        } else {
            writer->pending = 0;
            writer->available = 0;
        }
        ++writer->bytes;
    }
    ++writer->page;
    return writer->page != writer->format.pages ||
           (writer->bytes == writer->format.bytes &&
            writer->frame == writer->format.frames);
}

bool ditto_pcm_stream_reader_init(DittoPcmStreamReader *reader,
                                  const DittoPcmEncoding *format)
{
    if (!reader || !ditto_pcm_format_valid(format)) return false;
    unsigned order = format->mode >= DITTO_PCM_DELTA0 &&
                     format->mode <= DITTO_PCM_DELTA2 ?
                     format->mode-DITTO_PCM_DELTA0 : 0;
    reader->format = *format;
    reader->pending = 0;
    reader->prev0 = order == 2 ? format->seed0 : 0;
    reader->prev1 = order == 2 ? format->seed1 :
                    order == 1 ? format->seed0 : 0;
    reader->frame = reader->bytes = 0;
    reader->available = 0;
    return true;
}

bool ditto_pcm_stream_reader_chunk(DittoPcmStreamReader *restrict reader,
                                   const uint8_t *restrict input, unsigned input_bytes,
                                   unsigned *input_used, int32_t *restrict output,
                                   unsigned output_frames, unsigned *output_written)
{
    if (!reader || (!input && input_bytes) || (!output && output_frames) ||
        !input_used || !output_written) return false;
    unsigned read = 0, written = 0;
    unsigned mode = reader->format.mode;
    if (mode == DITTO_PCM_RAW32 && !reader->available && input_bytes >= 4u) {
        unsigned count = reader->format.frames-reader->frame;
        if (count > output_frames) count = output_frames;
        if (count > input_bytes/4u) count = input_bytes/4u;
#if __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
        if (count) __builtin_memcpy(output,input,count*sizeof(*output));
#else
        for (unsigned k=0; k<count; ++k) {
            uint32_t sample = (uint32_t)input[4*k] |
                ((uint32_t)input[4*k+1] << 8) |
                ((uint32_t)input[4*k+2] << 16) |
                ((uint32_t)input[4*k+3] << 24);
            output[k] = (int32_t)sample;
        }
#endif
        reader->frame += count;
        reader->bytes += count*4u;
        *input_used = count*4u;
        *output_written = count;
        return reader->frame != reader->format.frames ||
               reader->bytes == reader->format.bytes;
    }
    if (mode == DITTO_PCM_ALIGNED24 || mode == DITTO_PCM_SIGNED24) {
        unsigned available = input_bytes;
        unsigned remaining = reader->format.bytes-reader->bytes;
        if (available > remaining) available = remaining;
        if (reader->available && written < output_frames) {
            while (reader->available < 24u && read < available) {
                reader->pending |= (uint64_t)input[read++] << reader->available;
                reader->available += 8u;
                ++reader->bytes;
            }
            if (reader->available == 24u) {
                uint32_t value = (uint32_t)reader->pending;
                uint32_t sample = mode == DITTO_PCM_SIGNED24 ?
                    value | ((value & 0x800000u) ? 0xff000000u : 0u) :
                    value << 8;
                output[written++] = (int32_t)sample;
                ++reader->frame;
                reader->pending = reader->available = 0;
            }
        }
        unsigned count = reader->format.frames-reader->frame;
        if (count > output_frames-written) count = output_frames-written;
        if (count > (available-read)/3u) count = (available-read)/3u;
        for (unsigned k=0; k<count; ++k) {
            unsigned offset = read+3u*k;
            uint32_t value = (uint32_t)input[offset] |
                ((uint32_t)input[offset+1u] << 8) |
                ((uint32_t)input[offset+2u] << 16);
            uint32_t sample = mode == DITTO_PCM_SIGNED24 ?
                value | ((value & 0x800000u) ? 0xff000000u : 0u) :
                value << 8;
            output[written+k] = (int32_t)sample;
        }
        written += count;
        read += 3u*count;
        reader->frame += count;
        reader->bytes += 3u*count;
        if (written < output_frames && reader->frame < reader->format.frames)
            while (read < available) {
                reader->pending |= (uint64_t)input[read++] << reader->available;
                reader->available += 8u;
                ++reader->bytes;
            }
        *input_used = read;
        *output_written = written;
        return reader->frame != reader->format.frames ||
               reader->bytes == reader->format.bytes;
    }
    unsigned order = mode >= DITTO_PCM_DELTA0 && mode <= DITTO_PCM_DELTA2 ?
                     mode-DITTO_PCM_DELTA0 : 0;
    unsigned bits = mode == DITTO_PCM_RAW32 ? 32u : reader->format.bits;
    while (written < output_frames && reader->frame < reader->format.frames) {
        uint32_t sample;
        if (mode == DITTO_PCM_CONSTANT) sample = reader->format.seed0;
        else if (reader->frame < order)
            sample = reader->frame ? reader->format.seed1 : reader->format.seed0;
        else {
            while (reader->available < bits && read < input_bytes &&
                   reader->bytes < reader->format.bytes) {
                reader->pending |= (uint64_t)input[read++] << reader->available;
                reader->available += 8u;
                ++reader->bytes;
            }
            if (reader->available < bits) break;
            uint32_t value = bits == 32u ? (uint32_t)reader->pending :
                             bits ? (uint32_t)reader->pending & ((1u << bits)-1u) : 0u;
            reader->pending >>= bits;
            reader->available -= bits;
            if (mode == DITTO_PCM_RAW32) sample = value;
            else if (mode == DITTO_PCM_ALIGNED24) sample = value << 8;
            else if (mode == DITTO_PCM_SIGNED24)
                sample = value | ((value & 0x800000u) ? 0xff000000u : 0u);
            else {
                uint32_t delta = (value >> 1) ^ (0u-(value & 1u));
                uint32_t predict = order == 2 ?
                    (reader->prev1 << 1)-reader->prev0 :
                    order == 1 ? reader->prev1 : 0u;
                sample = predict+delta;
                reader->prev0 = reader->prev1;
                reader->prev1 = sample;
            }
        }
        output[written++] = (int32_t)sample;
        ++reader->frame;
    }
    *input_used = read;
    *output_written = written;
    return reader->frame != reader->format.frames ||
           reader->bytes == reader->format.bytes;
}

enum { DITTO_PCM_SKIP, DITTO_PCM_FULL, DITTO_PCM_SPARSE };

typedef struct {
    DittoPcmEncoding full;
    uint8_t strategy, dirty_mask, program_pages;
} DittoPcmUpdatePlan;

enum {
    DITTO_PCM_EXTENT_FULL = 0,
    DITTO_PCM_EXTENT_OVERLAY = 1
};

typedef struct {
    uint32_t first_row;
    uint8_t pages, footer, kind;
} DittoPcmLocator;

bool ditto_pcm_pack_locator(const DittoPcmLocator *locator, uint8_t out[3])
{
    if (!locator || !out || locator->first_row >= (1u << 18) ||
        locator->pages > 4 || locator->footer > 1 ||
        locator->kind > DITTO_PCM_EXTENT_OVERLAY ||
        (locator->footer && !locator->pages) ||
        (!locator->pages && locator->first_row) ||
        (locator->pages && (locator->first_row < 64u ||
         locator->first_row%64u+locator->pages>64u)) ||
        (locator->kind == DITTO_PCM_EXTENT_OVERLAY &&
         (locator->pages != 1u || locator->footer))) return false;
    uint32_t value = locator->first_row | ((uint32_t)locator->pages << 18) |
        ((uint32_t)locator->footer << 21) | ((uint32_t)locator->kind << 22);
    out[0] = (uint8_t)value;
    out[1] = (uint8_t)(value >> 8);
    out[2] = (uint8_t)(value >> 16);
    return true;
}

bool ditto_pcm_unpack_locator(const uint8_t in[3], DittoPcmLocator *locator)
{
    if (!in || !locator) return false;
    uint32_t value = (uint32_t)in[0] | ((uint32_t)in[1] << 8) |
        ((uint32_t)in[2] << 16);
    *locator = (DittoPcmLocator){value & ((1u << 18)-1u),
        (uint8_t)((value >> 18) & 7u),
        (uint8_t)((value >> 21) & 1u),
        (uint8_t)((value >> 22) & 3u)};
    uint8_t check[3];
    return ditto_pcm_pack_locator(locator,check);
}

typedef struct {
    uint16_t block;
    uint8_t next_page;
    bool closed;
} DittoPcmRowAllocator;

bool ditto_pcm_row_bind(DittoPcmRowAllocator *allocator, uint16_t block,
                        unsigned physical_blocks, bool verified_erased)
{
    if (!allocator || !block || block >= physical_blocks ||
        physical_blocks > 4096u || block == physical_blocks/2u ||
        !verified_erased ||
        (allocator->block && !allocator->closed && allocator->next_page < 64u))
        return false;
    allocator->block = block;
    allocator->next_page = 0;
    allocator->closed = false;
    return true;
}

bool ditto_pcm_row_allocate(DittoPcmRowAllocator *allocator, unsigned pages,
                            uint32_t *first_row)
{
    if (!allocator || !first_row || pages > 4u) return false;
    if (!pages) {
        *first_row = 0;
        return true;
    }
    if (!allocator->block || allocator->closed ||
        pages > 64u-allocator->next_page) return false;
    *first_row = (uint32_t)allocator->block*64u+allocator->next_page;
    allocator->next_page += (uint8_t)pages;
    if (allocator->next_page == 64u) allocator->closed = true;
    return true;
}

void ditto_pcm_row_abandon(DittoPcmRowAllocator *allocator)
{
    if (allocator) allocator->closed = true;
}

typedef struct {
    uint8_t base[3];
    uint8_t overlays[9];
} DittoPcmCowMap;

_Static_assert(sizeof(DittoPcmCowMap) == 12, "COW descriptor size");

bool ditto_pcm_cow_init(DittoPcmCowMap *map, const DittoPcmLocator *base)
{
    if (!map || !base || base->kind != DITTO_PCM_EXTENT_FULL ||
        !ditto_pcm_pack_locator(base,map->base)) return false;
    for (unsigned i=0; i<sizeof(map->overlays); ++i) map->overlays[i] = 0;
    return true;
}

uint32_t ditto_pcm_cow_page(const DittoPcmCowMap *map, unsigned page)
{
    if (!map || page >= 4u) return 0;
    unsigned bit = page*18u, byte = bit/8u;
    uint32_t value = (uint32_t)map->overlays[byte] |
        ((uint32_t)map->overlays[byte+1u] << 8) |
        ((uint32_t)map->overlays[byte+2u] << 16);
    return (value >> (bit & 7u)) & ((1u << 18)-1u);
}

bool ditto_pcm_cow_update(DittoPcmCowMap *map, unsigned page, uint32_t row,
                          unsigned blocks)
{
    if (!map || page >= 4u || row < 64u || row >= (1u << 18) ||
        blocks < 2u || blocks > 4096u || row/64u >= blocks ||
        row/64u == blocks/2u) return false;
    DittoPcmLocator base;
    if (!ditto_pcm_unpack_locator(map->base,&base) ||
        base.kind != DITTO_PCM_EXTENT_FULL ||
        (base.pages && (base.first_row/64u >= blocks ||
         base.first_row/64u == blocks/2u)) ||
        (base.pages && row >= base.first_row &&
         row < base.first_row+base.pages)) return false;
    for (unsigned i=0; i<4u; ++i)
        if (i != page && ditto_pcm_cow_page(map,i) == row) return false;
    unsigned bit = page*18u, byte = bit/8u, shift = bit & 7u;
    uint32_t packed = (uint32_t)map->overlays[byte] |
        ((uint32_t)map->overlays[byte+1u] << 8) |
        ((uint32_t)map->overlays[byte+2u] << 16);
    packed = (packed & ~(((1u << 18)-1u) << shift)) | row << shift;
    map->overlays[byte] = (uint8_t)packed;
    map->overlays[byte+1u] = (uint8_t)(packed >> 8);
    map->overlays[byte+2u] = (uint8_t)(packed >> 16);
    return true;
}

unsigned ditto_pcm_cow_pages(const DittoPcmCowMap *map)
{
    if (!map) return 0;
    unsigned count = 0;
    for (unsigned i=0; i<4u; ++i) count += ditto_pcm_cow_page(map,i) != 0;
    return count;
}

typedef struct {
    void *context;
    bool (*start)(void *,uint32_t,int32_t *,bool);
    int (*poll)(void *);
    bool (*reserve)(void *,uint32_t);
    bool (*stable)(void *,uint32_t);
} DittoPcmMediaPort;

typedef enum {
    DITTO_PCM_MEDIA_IDLE, DITTO_PCM_MEDIA_WRITE,
    DITTO_PCM_MEDIA_WRITE_OVERLAY, DITTO_PCM_MEDIA_READ, DITTO_PCM_MEDIA_OVERLAY,
    DITTO_PCM_MEDIA_DONE, DITTO_PCM_MEDIA_FAILED
} DittoPcmMediaPhase;

typedef struct {
    DittoPcmMediaPort port;
    DittoPcmRowAllocator *allocator;
    DittoPcmStreamWriter writer;
    DittoPcmStreamReader reader;
    DittoPcmEncoding format;
    DittoPcmLocator locator;
    DittoPcmCowMap cow;
    const int32_t *source;
    int32_t *output;
    int32_t *scratch, *read_target;
    uint32_t revision, overlay_row, physical_blocks;
    uint16_t decoded;
    uint8_t page, overlay, dirty_mask;
    bool busy, writing, overlay_write, native4k;
    DittoPcmMediaPhase phase;
} DittoPcmMedia;

bool ditto_pcm_media_init(DittoPcmMedia *media, DittoPcmMediaPort port,
                          int32_t scratch[DITTO_PCM_PAGE_BYTES/4u])
{
    if (!media || !port.start || !port.poll || !port.reserve ||
        !port.stable || !scratch || ((uintptr_t)scratch & 31u)) return false;
    *media = (DittoPcmMedia){.port=port,.scratch=scratch,
                              .phase=DITTO_PCM_MEDIA_IDLE};
    return true;
}

static bool pcm_dma_page_direct(const void *data)
{
    uintptr_t address = (uintptr_t)data;
    return !(address & 7u) &&
        address >= 0x1fff0000u &&
        address <= 0x20010000u - DITTO_PCM_PAGE_BYTES &&
        (address >= 0x20000000u ||
         address <= 0x20000000u - DITTO_PCM_PAGE_BYTES);
}

static unsigned physical_pages(unsigned logical, bool native4k)
{
    return (logical+native4k)>>native4k;
}

static unsigned raw_pages(unsigned frames, bool native4k)
{
    return physical_pages((frames+511u)/512u,native4k);
}

bool ditto_pcm_media_write_planned(DittoPcmMedia *media, DittoPcmRowAllocator *allocator,
                           const int32_t *source, const DittoPcmEncoding *plan,
                           uint32_t revision)
{
    if (!media || media->phase != DITTO_PCM_MEDIA_IDLE ||
        !media->port.stable(media->port.context,revision) ||
        !plan ||
        !ditto_pcm_stream_writer_init_planned(&media->writer,source,
                                              plan)) return false;
    media->format = *plan;
    media->writer.seed_bytes = inline_seed_bytes(plan);
    if (media->writer.seed_bytes) media->format.seed0 = media->format.seed1 = 0;
    uint32_t row = 0;
    unsigned pages = physical_pages(plan->pages,media->native4k);
    if (pages && (!allocator || !ditto_pcm_row_allocate(allocator,pages,&row)))
        return false;
    media->allocator = allocator;
    media->locator = (DittoPcmLocator){row,pages,0,
                                       DITTO_PCM_EXTENT_FULL};
    media->source = source;
    media->revision = revision;
    media->writing = true;
    media->overlay_write = false;
    media->dirty_mask = 0;
    media->overlay_row = 0;
    media->page = media->overlay = 0;
    media->busy = false;
    media->phase = media->format.pages ? DITTO_PCM_MEDIA_WRITE :
                   DITTO_PCM_MEDIA_DONE;
    return true;
}

bool ditto_pcm_media_write(DittoPcmMedia *media, DittoPcmRowAllocator *allocator,
                           const int32_t *source, unsigned frames, uint32_t revision)
{
    DittoPcmEncoding plan;
    return ditto_pcm_plan(source,frames,&plan) &&
        ditto_pcm_media_write_planned(media,allocator,source,&plan,revision);
}

bool ditto_pcm_media_write_overlay(DittoPcmMedia *media,
                  DittoPcmRowAllocator *allocator,
                  const DittoPcmLocator *base,
                  const DittoPcmEncoding *format,
                  const DittoPcmCowMap *existing,
                  const DittoPcmUpdatePlan *plan,
                  const int32_t *source, unsigned physical_blocks,
                  uint32_t revision)
{
    if (!media || media->phase != DITTO_PCM_MEDIA_IDLE ||
        !allocator || !base || !format || !existing || !plan || !source ||
        physical_blocks < 2u || physical_blocks > 4096u ||
        !ditto_pcm_format_valid(format) ||
        physical_pages(format->pages,media->native4k) != base->pages ||
        (base->pages && (base->first_row < 64u ||
         base->first_row/64u >= physical_blocks ||
         base->first_row/64u == physical_blocks/2u ||
         base->first_row%64u+base->pages > 64u)) ||
        plan->strategy != DITTO_PCM_SPARSE ||
        !plan->dirty_mask ||
        (plan->dirty_mask & ~((1u << (raw_pages(format->frames,media->native4k)))-1u)) ||
        !media->port.stable(media->port.context,revision)) return false;
    DittoPcmCowMap cow;
    if (!ditto_pcm_cow_init(&cow,base)) return false;
    for (unsigned i=0; i<sizeof cow.base; ++i)
        if (existing->base[i]!=cow.base[i]) return false;
    unsigned mask = plan->dirty_mask;
    for (unsigned page=0; page<4u; ++page) {
        uint32_t row = ditto_pcm_cow_page(existing,page);
        if (row && (page >= raw_pages(format->frames,media->native4k) ||
                    !ditto_pcm_cow_update(&cow,page,row,physical_blocks)))
            return false;
        if (row) mask |= 1u << page;
    }
    unsigned pages = raw_pages(format->frames,media->native4k);
    if (!((format->mode == DITTO_PCM_RAW32 &&
           base->pages == pages && format->bits == 32u) ||
          (format->mode == DITTO_PCM_CONSTANT && !format->pages) ||
          (format->mode >= DITTO_PCM_DELTA0 &&
           format->mode <= DITTO_PCM_SIGNED24 &&
           base->pages + (unsigned)__builtin_popcount(mask) <= pages)))
        return false;
    unsigned writes = (unsigned)__builtin_popcount(plan->dirty_mask);
    if (writes != plan->program_pages || allocator->closed || !allocator->block ||
        writes > 64u-allocator->next_page) return false;
    media->cow = cow;
    media->allocator = allocator;
    media->source = source;
    media->format = *format;
    media->locator = *base;
    media->revision = revision;
    media->physical_blocks = physical_blocks;
    media->dirty_mask = plan->dirty_mask;
    media->overlay = 0;
    media->overlay_row = 0;
    media->busy = false;
    media->writing = true;
    media->overlay_write = true;
    media->phase = DITTO_PCM_MEDIA_WRITE_OVERLAY;
    return true;
}

bool ditto_pcm_media_read(DittoPcmMedia *media, const DittoPcmLocator *locator,
                          const DittoPcmEncoding *format,
                          const DittoPcmCowMap *cow, unsigned physical_blocks,
                          int32_t output[DITTO_PCM_GROUP_FRAMES])
{
    if (!media || media->phase != DITTO_PCM_MEDIA_IDLE || !locator || !format ||
        !cow || !output || format->version != DITTO_PCM_CODEC_VERSION ||
        format->mode > DITTO_PCM_SIGNED24 ||
        physical_pages(format->pages,media->native4k) != locator->pages ||
        physical_blocks < 2u || physical_blocks > 4096u ||
        (locator->pages && (locator->first_row < 64u ||
         locator->first_row/64u >= physical_blocks ||
         locator->first_row/64u == physical_blocks/2u ||
         locator->first_row%64u+locator->pages > 64u)) ||
        !ditto_pcm_stream_reader_init(&media->reader,format)) return false;
    DittoPcmCowMap expected;
    if (!ditto_pcm_cow_init(&expected,locator)) return false;
    for (unsigned i=0; i<3u; ++i)
        if (expected.base[i] != cow->base[i]) return false;
    for (unsigned page=0; page<4u; ++page) {
        uint32_t row = ditto_pcm_cow_page(cow,page);
        if (!row) continue;
        if (page >= raw_pages(format->frames,media->native4k) ||
            !ditto_pcm_cow_update(&expected,page,row,physical_blocks))
            return false;
    }
    media->cow = expected;
    media->locator = *locator;
    media->format = *format;
    media->output = output;
    media->page = media->overlay = 0;
    media->decoded = 0;
    media->busy = false;
    media->phase = locator->pages ? DITTO_PCM_MEDIA_READ :
                   DITTO_PCM_MEDIA_OVERLAY;
    if (!locator->pages &&
        (!ditto_pcm_decode(NULL,0,format,output,format->frames) ||
         !format->frames)) return media->phase = DITTO_PCM_MEDIA_FAILED,false;
    media->writing = false;
    media->overlay_write = false;
    media->dirty_mask = 0;
    media->overlay_row = 0;
    return true;
}

int ditto_pcm_media_service(DittoPcmMedia *media)
{
    if (!media || media->phase == DITTO_PCM_MEDIA_FAILED) return -1;
    if (media->phase == DITTO_PCM_MEDIA_IDLE) return -1;
    if (media->phase == DITTO_PCM_MEDIA_DONE)
        return !media->writing ||
               media->port.stable(media->port.context,media->revision) ?
               1 : -1;
    unsigned words = 512u << media->native4k;
    if (media->busy) {
        int result = media->port.poll(media->port.context);
        if (!result || result == 2) return 0;
        media->busy = false;
        if (result != 1) goto failed;
        if (media->phase == DITTO_PCM_MEDIA_READ) {
            if (media->format.mode == DITTO_PCM_RAW32) {
                unsigned frames = media->format.frames-media->page*words;
                if (frames > words) frames = words;
                if (media->read_target != media->output+media->page*words)
                    __builtin_memcpy(media->output+media->page*words,
                                     media->scratch,frames*sizeof(*media->scratch));
                media->decoded += (uint16_t)frames;
            } else {
                unsigned used=0,produced=0;
                unsigned prefix = media->page ? 0 : inline_seed_bytes(&media->format);
                const uint8_t *input = (const uint8_t *)media->scratch;
                if (prefix) {
                    DittoPcmEncoding fmt = media->format;
                    for (unsigned i=0; i<prefix; ++i) {
                        uint32_t *seed = i<4 ? &fmt.seed0 : &fmt.seed1;
                        if (!(i&3u)) *seed = 0;
                        *seed |= (uint32_t)input[i] << (8u*(i&3u));
                    }
                    if (!ditto_pcm_stream_reader_init(&media->reader,&fmt)) goto failed;
                }
                unsigned bytes = media->format.bytes-media->reader.bytes;
                if (bytes > words*4u-prefix) bytes = words*4u-prefix;
                if (!ditto_pcm_stream_reader_chunk(&media->reader,
                    input+prefix,bytes,&used,
                    media->output+media->decoded,
                    media->format.frames-media->decoded,&produced) ||
                    used != bytes) goto failed;
                media->decoded += (uint16_t)produced;
            }
            ++media->page;
            if (media->page == media->locator.pages) {
                if (media->format.mode != DITTO_PCM_RAW32 &&
                    (media->decoded != media->format.frames ||
                     media->reader.bytes != media->format.bytes)) goto failed;
                media->phase = DITTO_PCM_MEDIA_OVERLAY;
            }
        } else if (media->phase == DITTO_PCM_MEDIA_OVERLAY) {
            unsigned frames = media->format.frames-(media->overlay*words);
            if (frames > words) frames = words;
            if (media->read_target != media->output+media->overlay*words)
                __builtin_memcpy(media->output+media->overlay*words,
                                 media->scratch,frames*sizeof(*media->scratch));
            ++media->overlay;
        } else if (media->phase == DITTO_PCM_MEDIA_WRITE) {
            if (!media->port.stable(media->port.context,media->revision))
                goto failed;
            ++media->page;
        } else if (media->phase == DITTO_PCM_MEDIA_WRITE_OVERLAY) {
            if (!media->port.stable(media->port.context,media->revision) ||
                !media->overlay_row ||
                !ditto_pcm_cow_update(&media->cow,media->overlay,
                                      media->overlay_row,media->physical_blocks))
                goto failed;
            media->dirty_mask &= (uint8_t)~(1u << media->overlay);
            media->overlay_row = 0;
            ++media->overlay;
        }
    }
    if (media->phase == DITTO_PCM_MEDIA_WRITE) {
        if (media->page == media->locator.pages) {
            media->phase = DITTO_PCM_MEDIA_DONE;
            return 1;
        }
        if (!media->port.stable(media->port.context,media->revision)) goto failed;
        int32_t *data = media->scratch;
        if (!media->native4k && media->format.mode==DITTO_PCM_RAW32 &&
            media->format.frames>=media->writer.frame+512u &&
            pcm_dma_page_direct(media->source+media->writer.frame)) {
            data = (int32_t *)(uintptr_t)(media->source+media->writer.frame);
            media->writer.frame += 512u;
            media->writer.bytes += DITTO_PCM_PAGE_BYTES;
            ++media->writer.page;
        } else if (!ditto_pcm_stream_writer_page(&media->writer,
                                                 (uint8_t *)media->scratch)) goto failed;
        if (media->native4k) {
            if (media->writer.page < media->format.pages) {
                if (!ditto_pcm_stream_writer_page(&media->writer,
                        (uint8_t *)(media->scratch+512))) goto failed;
            } else __builtin_memset(media->scratch+512,0xffu,
                                    512u*sizeof(*media->scratch));
        }
        if (!media->port.reserve(media->port.context,
                                 media->locator.first_row+media->page) ||
            !media->port.start(media->port.context,
                               media->locator.first_row+media->page,
                               data,true)) goto failed;
        media->busy = true;
        return 0;
    }
    if (media->phase == DITTO_PCM_MEDIA_WRITE_OVERLAY) {
        if (!media->port.stable(media->port.context,media->revision))
            goto failed;
        if (!media->dirty_mask) {
            media->phase = DITTO_PCM_MEDIA_DONE;
            return 1;
        }
        while (media->overlay < 4u &&
               !(media->dirty_mask & (1u << media->overlay)))
            ++media->overlay;
        if (media->overlay >= 4u || !media->allocator ||
            !ditto_pcm_row_allocate(media->allocator,1u,&media->overlay_row))
            goto failed;
        unsigned start = media->overlay*words;
        unsigned frames = media->format.frames-start;
        if (frames > words) frames = words;
        int32_t *data = media->scratch;
        if (!media->native4k && frames==words &&
            pcm_dma_page_direct(media->source+start))
            data = (int32_t *)(uintptr_t)(media->source+start);
        else {
            __builtin_memcpy(media->scratch,media->source+start,
                             frames*sizeof(*media->scratch));
            if (frames < words)
                __builtin_memset(media->scratch+frames,0,
                                 (words-frames)*sizeof(*media->scratch));
        }
        if (!media->port.reserve(media->port.context,media->overlay_row) ||
            !media->port.start(media->port.context,media->overlay_row,
                               data,true)) goto failed;
        media->busy = true;
        return 0;
    }
    if (media->phase == DITTO_PCM_MEDIA_READ) {
        if (media->format.mode == DITTO_PCM_RAW32)
            while (media->page < media->locator.pages &&
                   ditto_pcm_cow_page(&media->cow,media->page))
                ++media->page;
        if (media->page == media->locator.pages) {
            media->phase = DITTO_PCM_MEDIA_OVERLAY;
        } else {
            int32_t *target = media->output+media->page*words;
            media->read_target = !media->native4k && media->format.frames>=(media->page+1u)*words &&
                media->format.mode==DITTO_PCM_RAW32 && pcm_dma_page_direct(target) ?
                target : media->scratch;
            if (!media->port.start(media->port.context,
                media->locator.first_row+media->page,media->read_target,false))
                goto failed;
            media->busy = true;
            return 0;
        }
    }
    if (media->phase == DITTO_PCM_MEDIA_OVERLAY) {
        while (media->overlay < raw_pages(media->format.frames,media->native4k)) {
            uint32_t row = ditto_pcm_cow_page(&media->cow,media->overlay);
            if (!row) { ++media->overlay; continue; }
            int32_t *target = media->output+media->overlay*words;
            media->read_target = !media->native4k && media->format.frames>=(media->overlay+1u)*words &&
                pcm_dma_page_direct(target) ?
                target : media->scratch;
            if (!media->port.start(media->port.context,row,media->read_target,false))
                goto failed;
            media->busy = true;
            return 0;
        }
        media->phase = DITTO_PCM_MEDIA_DONE;
        return 1;
    }
    return 0;
failed:
    if ((media->phase == DITTO_PCM_MEDIA_WRITE ||
         media->phase == DITTO_PCM_MEDIA_WRITE_OVERLAY) && media->allocator)
        ditto_pcm_row_abandon(media->allocator);
    media->phase = DITTO_PCM_MEDIA_FAILED;
    return -1;
}

bool ditto_pcm_media_written_overlay(const DittoPcmMedia *media,
                                      DittoPcmCowMap *cow)
{
    if (!media || !cow || media->phase != DITTO_PCM_MEDIA_DONE ||
        media->dirty_mask || media->overlay_row || !media->writing ||
        !media->overlay_write ||
        !media->port.stable(media->port.context,media->revision)) return false;
    *cow = media->cow;
    return true;
}

bool ditto_pcm_media_written(const DittoPcmMedia *media,
                             DittoPcmLocator *locator,
                             DittoPcmEncoding *format)
{
    if (!media || !locator || !format || !media->writing ||
        media->overlay_write || media->phase != DITTO_PCM_MEDIA_DONE ||
        !media->port.stable(media->port.context,media->revision)) return false;
    *locator = media->locator;
    *format = media->format;
    return true;
}

void ditto_pcm_media_reset(DittoPcmMedia *media)
{
    if (!media || media->busy) return;
    if ((media->phase == DITTO_PCM_MEDIA_WRITE ||
         media->phase == DITTO_PCM_MEDIA_WRITE_OVERLAY) && media->allocator)
        ditto_pcm_row_abandon(media->allocator);
    media->phase = DITTO_PCM_MEDIA_IDLE;
}
