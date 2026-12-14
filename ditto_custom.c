#include <stdatomic.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <limits.h>

enum {
    DITTO_CUSTOM_MIDI_QUEUE_BYTES = 512,
    DITTO_CUSTOM_MIDI_QUEUE_MASK = DITTO_CUSTOM_MIDI_QUEUE_BYTES - 1,
    MIDI_REPLY_BYTES = 256,
    MIDI_REPLY_SPACE = 4 * ((MIDI_REPLY_BYTES + 2) / 3),
    DITTO_CUSTOM_AUDIO_FADE_FRAMES = 64,
    DITTO_UPDATE_COUNT = 32
};

typedef struct {
    _Atomic uint32_t read_position;
    _Atomic uint32_t write_position;
    _Atomic uint32_t rejected_frames;
    uint8_t data[DITTO_CUSTOM_MIDI_QUEUE_BYTES];
} DittoCustomMidiTx;

typedef struct {
    uint32_t wet_level_q31;
    uint32_t missing_bank_events;
    uint32_t transition_step;
    int32_t transition_origin;
    int32_t last_output;
    uint32_t clipped_frames;
    bool bank_ready;
} DittoCustomAudio;

void ditto_custom_audio_initialize(DittoCustomAudio *audio)
{
    audio->wet_level_q31 = INT32_MAX;
    audio->missing_bank_events = 0u;
    audio->clipped_frames = 0u;
    audio->transition_step = DITTO_CUSTOM_AUDIO_FADE_FRAMES;
    audio->transition_origin = 0;
    audio->last_output = 0;
    audio->bank_ready = false;
}

static int64_t scale_audio(int64_t sample, uint32_t gain)
{
    if (gain >= INT32_MAX) return sample;
    if (sample == (int32_t)sample) {
        int64_t product = (int64_t)(int32_t)sample * gain;
        int64_t integer = product >> 31;
        uint32_t low = (uint32_t)product & INT32_MAX;
        return integer + (low + (integer & 1u) > 0x40000000u);
    }
    int64_t whole = (int32_t)(sample >> 31) * (int64_t)gain;
    int64_t fraction = (int64_t)((uint32_t)sample & INT32_MAX) * gain;
    int64_t integer = whole + (fraction >> 31);
    uint32_t low = (uint32_t)fraction & INT32_MAX;
    return integer + (low + (integer & 1u) > 0x40000000u);
}

int64_t ditto_custom_mix_q31(int32_t playback, int32_t overdub,
                             uint32_t overdub_gain_q31)
{
    return playback + scale_audio(overdub, overdub_gain_q31);
}

int32_t ditto_custom_render_wet(DittoCustomAudio *audio, int64_t sample,
                                bool bank_ready)
{
    int64_t target = bank_ready ? scale_audio(sample, audio->wet_level_q31) : 0;

    if (audio->bank_ready != bank_ready) {
        audio->transition_origin = audio->last_output;
        audio->transition_step = 0u;
        audio->bank_ready = bank_ready;
        if (!bank_ready) {
            audio->missing_bank_events++;
        }
    }

    if (audio->transition_step < DITTO_CUSTOM_AUDIO_FADE_FRAMES) {
        uint32_t step = ++audio->transition_step;
        int64_t blended =
            (int64_t)audio->transition_origin *
                (DITTO_CUSTOM_AUDIO_FADE_FRAMES - step) +
            (int64_t)target * step;
        target = blended / DITTO_CUSTOM_AUDIO_FADE_FRAMES;
    }

    if (target > INT32_MAX || target < INT32_MIN) {
        audio->clipped_frames++;
        target = target > 0 ? INT32_MAX : INT32_MIN;
    }
    audio->last_output = (int32_t)target;
    return audio->last_output;
}

bool ditto_custom_queue_sysex(DittoCustomMidiTx *queue,
                             const uint8_t *sysex, size_t length)
{
    if (queue == NULL || sysex == NULL ||
        length < 2u ||
        length > 3u * ((DITTO_CUSTOM_MIDI_QUEUE_BYTES - 1u) / 4u) ||
        sysex[0] != 0xf0u || sysex[length - 1u] != 0xf7u) {
        return false;
    }

    for (size_t index = 1u; index < length - 1u; index++) {
        if ((sysex[index] & 0x80u) != 0u) {
            return false;
        }
    }

    uint32_t required_bytes = (uint32_t)(((length + 2u) / 3u) * 4u);
    uint32_t write = atomic_load_explicit(&queue->write_position,
                                          memory_order_relaxed);
    uint32_t read = atomic_load_explicit(&queue->read_position,
                                         memory_order_acquire);
    uint32_t used = write - read;

    if (used >= DITTO_CUSTOM_MIDI_QUEUE_BYTES ||
        required_bytes > DITTO_CUSTOM_MIDI_QUEUE_BYTES - 1u - used) {
        atomic_fetch_add_explicit(&queue->rejected_frames, 1u,
                                  memory_order_relaxed);
        return false;
    }

    for (size_t offset = 0u; offset < length;) {
        size_t remaining = length - offset;
        uint32_t count = remaining < 3u ? (uint32_t)remaining : 3u;
        uint8_t packet_type = remaining <= 3u
            ? (uint8_t)(4u + count)
            : 4u;

        queue->data[write++ & DITTO_CUSTOM_MIDI_QUEUE_MASK] = packet_type;
        for (uint32_t index = 0u; index < 3u; index++) {
            queue->data[write++ & DITTO_CUSTOM_MIDI_QUEUE_MASK] =
                index < count ? sysex[offset + index] : 0u;
        }
        offset += count;
    }

    atomic_store_explicit(&queue->write_position, write,
                          memory_order_release);
    return true;
}

bool ditto_custom_pop_midi_packet(DittoCustomMidiTx *queue,
                                  uint8_t packet[4])
{
    if (queue == NULL || packet == NULL) {
        return false;
    }

    uint32_t read = atomic_load_explicit(&queue->read_position,
                                         memory_order_relaxed);
    uint32_t write = atomic_load_explicit(&queue->write_position,
                                          memory_order_acquire);
    if (write - read < 4u) {
        return false;
    }

    for (uint32_t index = 0u; index < 4u; index++) {
        packet[index] = queue->data[read++ & DITTO_CUSTOM_MIDI_QUEUE_MASK];
    }

    atomic_store_explicit(&queue->read_position, read,
                          memory_order_release);
    return true;
}

typedef enum {
    SWITCH_NONE, SWITCH_RELEASE, SWITCH_PRESS, SWITCH_DOUBLE,
    SWITCH_HOLD, SWITCH_EXTENDED
} SwitchEvent;

typedef struct {
    uint32_t press_frames, release_frames;
    uint32_t double_frames, hold_frames, extended_frames, bounce_frames;
    uint32_t candidate, edge;
    bool pressed, changing, repeat_allowed, held, extended, seen_edge;
} Footswitch;

bool footswitch_initialize(Footswitch *sw, uint32_t rate,
                           uint32_t press_frames, uint32_t release_frames)
{
    if (!rate || rate > UINT32_MAX / 13000u || !press_frames || !release_frames) {
        return false;
    }
    *sw = (Footswitch){
        .press_frames = press_frames,
        .release_frames = release_frames,
        .double_frames = rate * 300u / 1000u,
        .hold_frames = rate,
        .extended_frames = rate * 13u,
        .bounce_frames = (rate + 99u) / 100u
    };
    return true;
}

__attribute__((section(".ramcode"))) SwitchEvent footswitch_sample(Footswitch *sw, uint32_t frame, bool pin_high)
{
    bool pressed = !pin_high;
    if (pin_high && !sw->pressed && !sw->changing && !sw->repeat_allowed)
        return SWITCH_NONE;
    // At exactly one second a new release edge still completes a hold.
    // A release candidate already in debounce started before the deadline.
    if (sw->pressed && !sw->changing && !sw->held && frame-sw->edge >= sw->hold_frames) {
        sw->held = true;
        return SWITCH_HOLD;
    }
    if (pressed != sw->pressed) {
        if (!sw->changing) {
            if (sw->seen_edge && frame - sw->edge < sw->bounce_frames)
                return SWITCH_NONE;
            sw->candidate = frame;
            sw->changing = true;
        }
        uint32_t required = pin_high ? sw->release_frames : sw->press_frames;
        if (frame - sw->candidate >= required - 1u) {
            bool repeat = sw->repeat_allowed &&
                          sw->candidate - sw->edge <= sw->double_frames;
            sw->edge = sw->candidate;
            sw->seen_edge = true;
            sw->changing = false;
            sw->pressed = !pin_high;
            sw->repeat_allowed = pin_high && !sw->held;
            sw->held = false;
            sw->extended = false;
            if (pin_high) {
                return SWITCH_RELEASE;
            }
            return repeat ? SWITCH_DOUBLE : SWITCH_PRESS;
        }
    } else if (sw->changing) {
        sw->changing = false;
    }

    uint32_t elapsed = frame - sw->edge;
    if (!sw->pressed) {
        if (!sw->changing && elapsed > sw->double_frames) {
            sw->repeat_allowed = false;
        }
    } else if (!sw->changing && !sw->extended && elapsed > sw->extended_frames) {
        sw->extended = true;
        return SWITCH_EXTENDED;
    }
    return SWITCH_NONE;
}

typedef enum { LOOP_EMPTY, LOOP_RECORD, LOOP_PLAY, LOOP_DUB, LOOP_STOP } LoopMode;

typedef enum {
    LOOP_IDLE, LOOP_BEGIN, LOOP_CLOSE, LOOP_RESUME, DUB_BEGIN,
    DUB_FINISH, DUB_COMMIT, DUB_CANCEL, DUB_UNDO, DUB_REDO, LOOP_HALT, LOOP_CLEAR
} LoopAction;

typedef struct {
    LoopMode mode, press_mode;
    uint32_t start, length, phase, limit;
    bool second, can_undo, can_redo, pending_dub;
} Transport;

static void close_loop(Transport *loop, uint32_t length)
{
    loop->length = length;
    loop->phase = 0;
    loop->mode = LOOP_PLAY;
}

LoopAction transport_event(Transport *loop, SwitchEvent event, uint32_t edge, bool single_tap)
{
    if (single_tap) {
        if (event == SWITCH_HOLD) {
            if ((loop->press_mode == LOOP_PLAY && loop->mode == LOOP_STOP) ||
                (loop->press_mode == LOOP_RECORD && loop->mode == LOOP_PLAY) ||
                (loop->press_mode == LOOP_STOP &&
                 (loop->mode == LOOP_PLAY || loop->mode == LOOP_STOP))) {
                *loop = (Transport){ .limit = loop->limit };
                return LOOP_CLEAR;
            }
            return LOOP_IDLE;
        }
        if (event == SWITCH_RELEASE) return LOOP_IDLE;
        if (event != SWITCH_PRESS && event != SWITCH_DOUBLE) return LOOP_IDLE;
        if (event == SWITCH_DOUBLE &&
            ((loop->mode == LOOP_STOP &&
              (loop->press_mode == LOOP_PLAY || loop->press_mode == LOOP_STOP)) ||
             (loop->mode == LOOP_PLAY && loop->press_mode == LOOP_STOP))) {
            *loop = (Transport){ .limit = loop->limit };
            return LOOP_CLEAR;
        }
        loop->press_mode = loop->mode;
        switch (loop->mode) {
        case LOOP_EMPTY:
            if (!loop->limit) return LOOP_IDLE;
            loop->start = edge;
            loop->mode = LOOP_RECORD;
            return LOOP_BEGIN;
        case LOOP_RECORD:
            close_loop(loop,edge-loop->start);
            return LOOP_CLOSE;
        case LOOP_PLAY:
            loop->mode = LOOP_STOP;
            loop->phase = 0;
            return LOOP_HALT;
        case LOOP_STOP:
            loop->mode = LOOP_PLAY;
            loop->phase = 0;
            return LOOP_RESUME;
        case LOOP_DUB:
            return LOOP_IDLE;
        }
        return LOOP_IDLE;
    }
    if (event == SWITCH_RELEASE && loop->pending_dub) {
        loop->pending_dub = false;
        loop->can_undo = true;
        loop->can_redo = false;
        return DUB_COMMIT;
    }
    if (event == SWITCH_HOLD) {
        // Keep the OEM long press from EMPTY on the path to the 13 s
        // indication. It can only cancel REC started by this same press.
        if (loop->second || loop->press_mode == LOOP_STOP ||
            (loop->press_mode == LOOP_EMPTY && loop->mode == LOOP_RECORD)) {
            *loop = (Transport){ .limit = loop->limit };
            return LOOP_CLEAR;
        }
        if (loop->press_mode == LOOP_PLAY || loop->press_mode == LOOP_DUB) {
            loop->mode = LOOP_PLAY;
            loop->pending_dub = false;
            // A direct hold to end DUB discards this take only. Swapping the
            // committed pair here would undo a second, earlier performance.
            if (loop->press_mode == LOOP_DUB) return DUB_CANCEL;
            if (loop->can_undo || loop->can_redo) {
                loop->can_undo = !loop->can_undo;
                loop->can_redo = !loop->can_redo;
                return loop->can_redo ? DUB_UNDO : DUB_REDO;
            }
            return DUB_CANCEL;
        }
        return LOOP_IDLE;
    }
    if (event != SWITCH_PRESS && event != SWITCH_DOUBLE) {
        return LOOP_IDLE;
    }
    if (loop->mode == LOOP_RECORD && edge == loop->start) {
        return LOOP_IDLE;
    }
    loop->press_mode = loop->mode;
    loop->second = event == SWITCH_DOUBLE && loop->mode != LOOP_EMPTY;
    if (loop->second) {
        if (loop->mode == LOOP_RECORD) {
            close_loop(loop, edge - loop->start);
        }
        loop->mode = LOOP_STOP;
        loop->pending_dub = false;
        loop->phase = 0;
        return LOOP_HALT;
    }
    switch (loop->mode) {
    case LOOP_EMPTY:
        if (!loop->limit) {
            return LOOP_IDLE;
        }
        loop->start = edge;
        loop->mode = LOOP_RECORD;
        return LOOP_BEGIN;
    case LOOP_RECORD:
        close_loop(loop, edge - loop->start);
        return LOOP_CLOSE;
    case LOOP_PLAY:
        loop->mode = LOOP_DUB;
        return DUB_BEGIN;
    case LOOP_DUB:
        loop->mode = LOOP_PLAY;
        loop->pending_dub = true;
        return DUB_FINISH;
    case LOOP_STOP:
        loop->mode = LOOP_PLAY;
        loop->phase = 0;
        return LOOP_RESUME;
    }
    return LOOP_IDLE;
}

LoopAction transport_advance(Transport *loop)
{
    if (loop->mode == LOOP_RECORD && ++loop->phase == loop->limit) {
        close_loop(loop, loop->limit);
        return LOOP_CLOSE;
    }
    if ((loop->mode == LOOP_PLAY || loop->mode == LOOP_DUB) &&
        ++loop->phase == loop->length) {
        loop->phase = 0;
    }
    return LOOP_IDLE;
}

typedef struct {
    uint32_t words[DITTO_UPDATE_COUNT];
    uint32_t read, write, rejected;
} UpdateQueue;

bool update_append(UpdateQueue *queue, uint32_t word)
{
    if (queue->write - queue->read >= DITTO_UPDATE_COUNT) {
        queue->rejected++;
        return false;
    }
    queue->words[queue->write++ % DITTO_UPDATE_COUNT] = word;
    return true;
}

bool update_pair(const UpdateQueue *queue, uint32_t remaining_bytes, uint32_t pair[2])
{
    if (remaining_bytes < 8u || queue->write - queue->read < 2u) {
        return false;
    }
    pair[0] = queue->words[queue->read % DITTO_UPDATE_COUNT];
    pair[1] = queue->words[(queue->read + 1u) % DITTO_UPDATE_COUNT];
    return true;
}

bool update_commit(UpdateQueue *queue, uint32_t expected_read)
{
    if (queue->read != expected_read || queue->write - queue->read < 2u) {
        return false;
    }
    queue->read += 2u;
    return true;
}

typedef struct {
    uint32_t tag, payload, position, marker;
} SavedLoop;

const SavedLoop *latest_complete_record(const SavedLoop *records, size_t count)
{
    const SavedLoop *latest = NULL;
    for (size_t i = 0; i < count; ++i) {
        const SavedLoop *entry = &records[i];
        if ((entry->tag >> 24) != 0xb3u || entry->marker != 0xb3000000u ||
            (entry->tag & 0xffffffu) == 0xffffffu) {
            continue;
        }
        uint32_t delta = latest ? (entry->tag - latest->tag) & 0xffffffu : 1u;
        if (delta && delta < 0x800000u) {
            latest = entry;
        }
    }
    return latest;
}

enum { HISTORY_FRAMES = 128, CODEC_LATENCY = 22 };

// Round once at acquisition to the DAC's signed 24-bit grid (ties to even).
// Every sum on this grid fits the existing 32-bit payload at shifts 0..8.
static inline int32_t pcm24(int32_t value)
{
    uint32_t bits = (uint32_t)value;
    if (value > 0x7fffff00) return 0x7fffff00;
    return (int32_t)((bits + 127u + ((bits >> 8) & 1u)) & ~255u);
}

static inline __attribute__((always_inline)) int32_t codec_input(uint32_t left, uint32_t right)
{
    static int32_t primary[CODEC_LATENCY+1], secondary[CODEC_LATENCY+1], weight;
    static unsigned cursor, remaining;
    int32_t a = (int32_t)(0u - (left + 1u));
    primary[cursor] = a;
    secondary[cursor] = (int32_t)(right + 1u);
    if (++cursor == CODEC_LATENCY+1) cursor = 0;
    if (a > 0x0732ae18 || a < -0x0732ae18) remaining = 2344;
    if (remaining) {
        --remaining;
        // The trigger frame itself is the first step. Reach unity by the
        // time the triggering sample leaves the look-ahead ring.
        const int32_t step = (INT32_MAX-1)/(CODEC_LATENCY+1)+1;
        weight = weight > INT32_MAX - step ? INT32_MAX : weight + step;
    } else {
        weight = (int32_t)(((int64_t)weight * 0x7fdfd2c5 >> 32) * 2);
    }
    int32_t b = (int32_t)((int64_t)secondary[cursor] * (INT32_MAX - weight) >> 32);
    int64_t lo = (int64_t)b * 0x0ccccccd >> 32;
    int64_t hi = weight ? (int64_t)primary[cursor] * weight >> 32 : 0;
    return pcm24((int32_t)((uint32_t)(hi + 2 * lo) << 1));
}

typedef struct {
    uint16_t history[64], position, count, value;
    uint32_t sum;
} LevelControl;

uint32_t level_update(LevelControl *level, uint16_t adc)
{
    uint16_t i = level->position;
    level->sum -= level->history[i];
    level->history[i] = adc & 4095u;
    level->sum += level->history[i];
    level->position = (i + 1u) & 63u;
    if (level->count < 64) {
        level->count++;
    }
    uint32_t average = level->count == 64u ? level->sum >> 6 : level->sum / level->count;
    if (average < 17u) average = 0;
    if (average >= 4079u) average = 4095;
    if (level->count == 1 || average == 0 || average == 4095 ||
        average >= level->value + 17u || level->value >= average + 17u) {
        level->value = (uint16_t)average;
    }
    return level->value == 4095 ? INT32_MAX : (uint32_t)level->value << 19;
}

static bool startup_minimum(const LevelControl *level)
{
    return level->count == 64u && level->sum < 64u*17u;
}

typedef struct {
    Footswitch pedal;
    Transport transport;
    DittoCustomAudio audio;
    int32_t history[HISTORY_FRAMES];
    uint32_t clock, extended_events, input_latency, switch_fade;
    bool playing;
} Looper;

static int32_t aligned_input(Looper *engine, uint32_t frame)
{
    uint32_t adjustment = engine->input_latency;
    if (adjustment >= engine->pedal.press_frames) adjustment = engine->pedal.press_frames - 1u;
    return engine->history[(frame + adjustment) % HISTORY_FRAMES];
}

// Smooth only physical Loop Level movements. No signal-dependent gain.
static void knob_level_step(Looper *engine, uint32_t level)
{
    uint32_t gain = engine->audio.wet_level_q31;
    if (level > INT32_MAX) level = INT32_MAX;
    if (gain == level) return;
    uint32_t step = 1u << 23;
    if (gain < level && level - gain > step) level = gain + step;
    if (gain > level && gain - level > step) level = gain - step;
    engine->audio.wet_level_q31 = level;
}

enum { NAND_BLOCK_PAGES = 64, NAND_BLOCKS = 2048, PAGE_WORDS = 512 };

typedef struct {
    uint16_t block;
    uint8_t page;
    bool dirty;
} BlockProbe;

typedef enum { PROBE_ERROR, PROBE_BUSY, PROBE_BAD, PROBE_DIRTY, PROBE_ERASED } ProbeStatus;

static ProbeStatus probe_block(BlockProbe *probe, unsigned block, unsigned markers,
                               int (*raw_page)(uint32_t,bool *))
{
    if (!probe->block) probe->block = block;
    if (!block || block!=probe->block) return PROBE_ERROR;
    bool marker = false;
    int blank = raw_page(block*NAND_BLOCK_PAGES+probe->page,&marker);
    if (blank==2) return PROBE_BUSY;
    ProbeStatus status;
    if (blank<0) status = PROBE_ERROR;
    else if (probe->page<markers && marker) status = PROBE_BAD;
    else {
        if (!blank) probe->dirty = true;
        if (++probe->page<markers || (!probe->dirty && probe->page<NAND_BLOCK_PAGES))
            return PROBE_BUSY;
        status = probe->dirty ? PROBE_DIRTY : PROBE_ERASED;
    }
    *probe = (BlockProbe){0};
    return status;
}

typedef struct {
    const uint16_t *blocks;
    uint32_t count;
} PageRegion;

enum { PAGE_ECC_FAILURE = -2, PAGE_PROGRAM_FAILURE = -3, PAGE_VERIFY_FAILURE = -4,
       BLOCK_ERASE_FAILURE = -5, PAGE_OBSOLETE_READ = -6, PAGE_VERIFY_STARTED = 2 };

typedef struct {
    void *context;
    bool (*start)(void *, uint32_t, int32_t *, bool);
    int (*poll)(void *);
    uint32_t timeout;
} PagePort;

typedef enum {
    TEST_MODE, SERIAL_SET, SERIAL_GET, VERSION, POT_VALUES, READ_ADDRESS, READ_FLASH_BLOCK,
    CLEAR_SETTINGS, CLEAR_BAD, CLEAR_APP, CLEAR_NAND, CLEAR_FACTORY,
    MEASURE_DRY, MEASURE_WET, BAD_WRITES, BAD_ENTRIES, REMOTE_PEDAL,
    ERASE_COUNTS, WRITE_COUNTS, FACTORY_ENTRIES, TEST_NAND, TEST_RESULT,
    TELEMETRY, NAND_INFO, NAND_WEAR, FLASH_LAYOUT, STAGE_STATUS, ENTER_BOOTLOADER,
    RESET_LOOPS, RESTART_APP, RESET_IRQ_MAX, COMMAND_COUNT
} Command;

static const char *const command_names[COMMAND_COUNT] = {
    "entertestmode", "serialset", "serialget", "getswver", "getpotvals",
    "readaddress", "readflashblock", "erasecurrentsettings", "erasenormalbadblocks",
    "eraseapp", "erasenand", "erasefactorybadblocks_usewithcare",
    "measuredrypath", "measurewetpath", "setbadwrites", "getbadblockentries",
    "setfswbackdoor", "getblockerasecounts", "getblockwritecounts",
    "getfactorybadblockentries", "startnandflashtest", "getnandflashtestresult",
    "getlooperstats", "getnandinfo", "getnandwear", "getflashlayout", "getstage",
    "enterbootloader", "resetloops", "restartapp", "resetirqmax"
};

typedef struct {
    DittoCustomMidiTx tx;
    uint8_t bytes[128];
    unsigned received;
    uint32_t malformed;
    bool test;
    bool (*execute)(Command, uint32_t, uint32_t *);
} Diagnostics;

static bool equal_text(const char *a, const char *b)
{
    while (*a && *a == *b) { ++a; ++b; }
    return *a == *b;
}

static bool parse_number(const char *s, unsigned base, uint32_t *value)
{
    if (!*s) return false;
    uint32_t result = 0;
    do {
        unsigned ch = (uint8_t)*s++;
        if (ch >= '0' && ch <= '9') ch -= '0';
        else if (ch >= 'a' && ch <= 'f') ch -= 'a' - 10;
        else if (ch >= 'A' && ch <= 'F') ch -= 'A' - 10;
        else return false;
        if (ch >= base || result > (UINT32_MAX - ch) / base) return false;
        result = result * base + ch;
    } while (*s);
    *value = result;
    return true;
}

static char *append_text(char *dst, const char *s)
{
    while (*s) *dst++ = *s++;
    return dst;
}

static char *append_number(char *dst, uint32_t n, unsigned base, bool sign)
{
    char digits[10];
    unsigned count = 0;
    if (sign && (int32_t)n < 0) {
        *dst++ = '-';
        n = 0u - n;
    }
    do {
        digits[count++] = "0123456789abcdef"[n % base];
        n /= base;
    } while (n);
    while (count) *dst++ = digits[--count];
    return dst;
}

static bool diagnostic_command(Diagnostics *d, char *line, char *out)
{
    char *arg = line;
    while (*arg && *arg != ' ') ++arg;
    if (*arg) {
        *arg++ = 0;
        if (!*arg) return false;
    }
    unsigned id = 0;
    while (id < COMMAND_COUNT && !equal_text(line, command_names[id])) ++id;
    if (id == COMMAND_COUNT) return false;
    uint32_t n = 0, values[16] = {0};
    switch (id) {
    case REMOTE_PEDAL:
        if (equal_text(arg, "press")) n = 1;
        else if (!equal_text(arg, "release")) return false;
        break;
    case READ_ADDRESS:
    case READ_FLASH_BLOCK:
        if (!parse_number(arg,16,&n) ||
            (n & (id == READ_FLASH_BLOCK ? 63u : 3u))) return false;
        break;
    case ENTER_BOOTLOADER:
        if (!equal_text(arg,"arm") && (!parse_number(arg,16,&n) || !n)) return false;
        break;
    case NAND_INFO:
        if (*arg && (!parse_number(arg,10,&n) || n!=1u)) return false;
        break;
    case VERSION:
    case SERIAL_SET:
    case BAD_WRITES:
    case BAD_ENTRIES:
    case ERASE_COUNTS:
    case WRITE_COUNTS:
    case FACTORY_ENTRIES: {
        bool negative = *arg == '-';
        if (!parse_number(arg + negative, 10, &n)) return false;
        if (negative) {
            if (id == SERIAL_SET && n <= 99999999u) n = 0u - n;
            else if ((id == ERASE_COUNTS || id == WRITE_COUNTS) && n == 1) n = 65535;
            else return false;
        }
        if ((id == SERIAL_SET && (!d->test || (!negative && n > 999999999u))) ||
            (id == VERSION && n != 1 && n != 2) ||
            (id == BAD_WRITES && n > 255) ||
            (id == BAD_ENTRIES && n > 57344 - 8) ||
            (id == FACTORY_ENTRIES && n > 512 - 16) ||
            ((id == ERASE_COUNTS || id == WRITE_COUNTS) &&
             n > 4096 - 16 && n != 65535)) return false;
        break;
    }
    default:
        if (*arg || (((id >= CLEAR_SETTINGS && id <= MEASURE_WET) ||
                       id == TEST_NAND || id == TEST_RESULT) && !d->test))
            return false;
    }
    if (id != VERSION && (!d->execute || !d->execute((Command)id, n, values)))
        return false;
    if (id == TEST_MODE) d->test = true;
    char *p = append_text(out, "OK");
    switch (id) {
    case VERSION:
        p = append_text(p, n == 1 ? " 2.0.00" : " 401");
        break;
    case ENTER_BOOTLOADER:
        if (!n) p = append_number(append_text(p, " "), values[0], 16, false);
        break;
    case POT_VALUES:
        p = append_number(append_text(p, " Pot 1 "), values[0], 10, false);
        p = append_number(append_text(p, " BatMA "), values[1], 10, false);
        p = append_number(append_text(p, " Bat "), values[2], 10, false);
        break;
    case READ_ADDRESS:
        p = append_number(append_text(p, " "), values[0] & 65535u, 16, false);
        p = append_number(append_text(p, " "), values[0] >> 16, 16, false);
        p = append_number(append_text(p, " "), values[0], 16, false);
        *p++ = ' ';
        break;
    case TEST_RESULT:
        p = values[1] ? append_text(p, " Wrong NAND device")
                      : append_number(append_text(p, " Err:"), values[0], 10, false);
        break;
    case BAD_ENTRIES:
        for (unsigned i = 0; i < 8; i += 2) {
            p = append_number(append_text(p, " ("), values[i], 10, false);
            p = append_number(append_text(p, ","), values[i+1], 10, false);
            *p++ = ')';
        }
        break;
    case SERIAL_GET:
    case RESET_IRQ_MAX:
    case TELEMETRY:
    case STAGE_STATUS:
    case READ_FLASH_BLOCK:
    case NAND_INFO:
    case NAND_WEAR:
    case FLASH_LAYOUT:
    case ERASE_COUNTS:
    case WRITE_COUNTS:
    case FACTORY_ENTRIES: {
        unsigned count = id == SERIAL_GET || id == RESET_IRQ_MAX ? 1 : id == TELEMETRY ? 8 :
            id == FLASH_LAYOUT ? 6 : id == NAND_WEAR ? 8 : 16;
        for (unsigned i = 0; i < count; ++i)
            p = append_number(append_text(p, " "), values[i],
                id == READ_FLASH_BLOCK || id == NAND_INFO || id == FLASH_LAYOUT ? 16 : 10,
                id != TELEMETRY && id != STAGE_STATUS && id != READ_FLASH_BLOCK &&
                id != NAND_INFO && id != NAND_WEAR && id != FLASH_LAYOUT);
        break;
    }
    default:
        break;
    }
    *append_text(p, "\r\n") = 0;
    return true;
}

static const uint8_t vendor_prefix[] = {0xf0, 0, 0x20, 0x1f, 0, 0x75};

static bool sysex_dispatch(Diagnostics *d, unsigned size)
{
    if (size < 8) return false;
    for (unsigned i = 0; i < sizeof vendor_prefix; ++i)
        if (d->bytes[i] != vendor_prefix[i]) return false;
    uint8_t type = d->bytes[6];
    char decoded[128];
    unsigned length = 0;
    for (unsigned i = 7; i < size - 1;) {
        unsigned mask = d->bytes[i++];
        if (i == size - 1) return false;
        unsigned bit = 64;
        for (; bit && i < size - 1; bit >>= 1)
            decoded[length++] = (char)(d->bytes[i++] | ((mask & bit) ? 128u : 0u));
        if (bit && (mask & ((bit << 1) - 1u))) return false;
    }
    if (type == 0x1c) {
        uint32_t ignored[16];
        return length == 2 && decoded[0] == 1 && (uint8_t)decoded[1] <= 1 &&
            d->execute && d->execute(REMOTE_PEDAL, decoded[1], ignored);
    }
    uint8_t frame[MIDI_REPLY_BYTES] = {0xf0,0,0x20,0x1f,0,0x75,1};
    unsigned pos = 7;
    if (type == 0x15) {
        if (length && !decoded[length-1]) --length;
        if (!length || length >= 64) return false;
        for (unsigned i = 0; i < length; ++i)
            if (decoded[i] < 32 || decoded[i] > 126) return false;
        decoded[length] = 0;
        char reply[208];
        if (!diagnostic_command(d, decoded, reply)) *append_text(reply,"ERROR\r\n") = 0;
        frame[6] = type;
        for (unsigned i = 0;; ++i) {
            if (i % 7 == 0) frame[pos++] = 0;
            frame[pos++] = (uint8_t)reply[i];
            if (!reply[i]) break;
        }
    } else if (type || length) return false;
    frame[pos++] = 0xf7;
    return ditto_custom_queue_sysex(&d->tx, frame, pos);
}

bool diagnostic_packet(Diagnostics *d, const uint8_t packet[4])
{
    unsigned cin = packet[0];
    if (cin < 4 || cin > 7) goto invalid;
    unsigned count = cin == 4 ? 3 : cin - 4;
    for (unsigned i = 1; i <= count; ++i) {
        uint8_t byte = packet[i];
        if (!d->received) {
            if (byte != 0xf0) goto invalid;
        } else if (cin != 4 && i == count) {
            if (byte != 0xf7) goto invalid;
        } else if (byte >= 128) goto invalid;
        if (d->received >= sizeof d->bytes) goto invalid;
        d->bytes[d->received++] = byte;
    }
    if (cin == 4) return true;
    if (!sysex_dispatch(d, d->received)) goto invalid;
    d->received = 0;
    return true;
invalid:
    d->received = 0;
    d->malformed++;
    return false;
}

enum { MAX_BLOCKS = 4096, BLOCK_WORDS = MAX_BLOCKS / 32 };
typedef enum { NO_WRITE, NEED_PAGE_ADAPTER, NFC_2K } NandBackend;
typedef struct {
    uint8_t id[8], id_bytes, parameter_copies, model[20];
    uint16_t blocks, page_bytes, spare_bytes, ecc_step, min_mv, max_mv;
    uint8_t ecc_bits, marker_count, marker_page[3], marker_byte;
    uint8_t address_cycles, ce, rb;
    bool legacy, qualified;
} NandProfile;

typedef struct {
    uint8_t id[8], id_bytes, model[20];
    const uint8_t *parameters, *markers;
    size_t parameter_bytes, marker_bytes;
    const uint32_t *retired, *marker_bad;
    unsigned retired_words, marker_bad_words, millivolts;
    uint8_t feature_90;
    bool vendor_match, features_verified, internal_ecc_off, oob_verified, markers_raw, factory_list_only;
} NandEvidence;

static __attribute__((unused)) void onfi_majority_three(uint8_t *pages)
{
    for (unsigned i=0; i<256u; ++i) {
        uint8_t a=pages[i], b=pages[256u+i], c=pages[512u+i];
        pages[i]=(a&b)|(a&c)|(b&c);
    }
}

bool nand_recognized(unsigned vendor, unsigned density)
{
    return (vendor == 0x2c || vendor == 0xec || vendor == 0xad || vendor == 0x98) &&
        (density == 0xda || density == 0xdc);
}

static bool nand_oem_profile(NandProfile *g, const uint8_t id[5])
{
    if (!g || !id || !nand_recognized(id[0],id[1])) return false;
    *g = (NandProfile){
        .id_bytes=5,
        .blocks=id[1]==0xdcu ? 4096u : 2048u,
        .page_bytes=2048u, .spare_bytes=64u, .ecc_bits=4u, .ecc_step=512u,
        .min_mv=2700u, .max_mv=3600u, .address_cycles=0x23u,
        .marker_count=2, .marker_page={0,1},
        .legacy=true, .qualified=true
    };
    for (unsigned i=0; i<5u; ++i) g->id[i]=id[i];
    g->model[0]='O';
    g->model[1]='E';
    g->model[2]='M';
    return true;
}

static uint32_t read_le32(const uint8_t *a)
{
    return a[0] | ((uint32_t)a[1] << 8) | ((uint32_t)a[2] << 16) | ((uint32_t)a[3] << 24);
}

static bool parameter_matches(const NandProfile *g, const uint8_t *a, bool *crc_valid)
{
    uint16_t crc = 0x4f4e;
    for (unsigned i=0; i<254; ++i) {
        crc ^= a[i] << 8;
        for (unsigned k=0; k<8; ++k)
            crc = (crc << 1) ^ ((crc & 0x8000) ? 0x8005 : 0);
    }
    *crc_valid = crc == (a[254] | a[255] << 8);
    if (!*crc_valid || read_le32(a) != 0x49464e4f ||
        !(a[4] | a[5]) || (a[6] & 1) || a[64] != g->id[0]) return false;
    for (unsigned i=0; i<20; ++i) if (a[44+i] != g->model[i]) return false;
    return read_le32(a+80) == g->page_bytes && (a[84] | a[85] << 8) == g->spare_bytes &&
        read_le32(a+92) == NAND_BLOCK_PAGES && read_le32(a+96) == g->blocks &&
        a[100] == 1 && a[101] == g->address_cycles && a[102] == 1 &&
        a[112] == g->ecc_bits && (g->ecc_step == 512 ||
            g->id[0] == 0xad || g->id[0] == 0xec);
}

typedef struct {
    uint8_t id[8], match, ecc;
    uint16_t spare;
    const char *name;
} NandModel;

static const NandModel nand_models[] = {
    {{0x2c,0xda,0x90,0x95,0x06},5,4,64,""},
    {{0x2c,0xdc,0x90,0x95,0x56},5,4,64,"MT29F4G08ABADA"},
    {{0xec,0xda,0x10,0x15,0x44},5,1,64,"K9F2G08U0C"},
    {{0xec,0xda,0x10,0x95,0x44},5,1,64,"K9F2G08U0A"},
    {{0xec,0xda,0x10,0x95,0x46},5,1,64,"K9F2G08U0D"},
    {{0xec,0xdc,0x10,0x95,0x54},5,1,64,"K9F4G08U0D"},
    {{0xec,0xdc,0x10,0x95,0x55},5,1,64,"K9F4G08U0E"},
    {{0xad,0xda,0x90,0x95,0x44},5,1,64,"H27U2G8F2C"},
    {{0xad,0xdc,0x90,0x95,0x54},5,1,64,"H27U4G8F2D"},
    {{0x98,0xda,0x90,0x15,0x76,0x14,0x03,0x00},8,1,64,"TC58NVG1S3ETA00"},
    {{0x98,0xda,0x90,0x15,0x76,0x16,0x08,0x00},8,8,128,"TC58NVG1S3H"},
    {{0x98,0xdc,0x90,0x15,0x76,0x14,0x03,0x10},8,1,64,"TC58NVG2S3ETA00"},
    {{0x98,0xdc,0x90,0x26,0x76,0x15,0x01,0x08},8,4,224,"TC58NVG2S0F"},
    {{0x98,0xdc,0x90,0x26,0x76,0x16,0x08,0x00},8,8,256,"TC58NVG2S0H"},
    {{0x98,0xdc,0x91,0x15,0x76},5,8,128,"TH58NVG2S3HBAI4"}
};

static const NandModel *nand_model(const uint8_t *id, unsigned bytes)
{
    if (!id || bytes<5 || bytes>8) return NULL;
    for (unsigned i=0; i<sizeof nand_models/sizeof nand_models[0]; ++i) {
        const NandModel *m = &nand_models[i];
        if (m->match > bytes || (id[0]==0x98u && bytes!=8u &&
            !(m->match==5u && id[1]==0xdcu && id[2]==0x91u))) continue;
        unsigned n = 0;
        while (n<m->match && id[n]==m->id[n]) ++n;
        if (n==m->match) return m;
    }
    return NULL;
}

static __attribute__((unused)) bool nand_profile(NandProfile *g, const uint8_t *id, unsigned bytes, const uint8_t *onfi)
{
    if (!g || !id) return false;
    const NandModel *m = nand_model(id,bytes);
    if (bytes==8u && (!m || m->match!=8u)) return false;
    bool onfi_model = onfi && bytes==5u &&
        nand_recognized(id[0],id[1]);
    bool oem_model = !onfi && nand_recognized(id[0],id[1]) &&
        (bytes==5u || (id[0]==0x98u && bytes==8u));
    if (!m && !onfi_model && !oem_model) return false;
    if (oem_model && !m && ((id[3] & 3u)!=1u ||
        ((id[3]>>4)&3u)!=1u || (id[3]&0x40u))) return false;
    if (id[0]==0x98u && bytes==5u && !onfi &&
        id[3]==0x15u && id[4]==0x76u && !m) return false;
    if (id[0]==0x98u && id[1]==0xdcu && bytes==5u &&
        id[2]==0x90u && id[3]==0x26u && id[4]==0x76u) return false;
    unsigned spare = onfi_model ?
        ((unsigned)onfi[84] | ((unsigned)onfi[85]<<8)) : m ? m->spare : 64u;
    unsigned ecc = onfi_model ? onfi[112] : m ? m->ecc : 4u;
    if (onfi_model && (read_le32(onfi+80)!=2048u ||
        (spare<64u || spare>128u) || ecc==0u || ecc>8u ||
        read_le32(onfi+92)!=64u ||
        read_le32(onfi+96)!=(id[1]==0xdc ? 4096u : 2048u) ||
        onfi[100]!=1u || onfi[101]!=0x23u || onfi[102]!=1u)) return false;
    bool large = spare>128, legacy = !onfi;
    *g = (NandProfile){.id_bytes=bytes,.parameter_copies=legacy ? 0 : 3,
        .blocks=id[1]==0xdc && !large ? 4096 : 2048,.page_bytes=large ? 4096 : 2048,
        .spare_bytes=spare,.ecc_bits=ecc,
        .ecc_step=id[0]==0xec || id[0]==0xad ? 528 : 512,
        .min_mv=2700,.max_mv=3600,.address_cycles=0x23,
        .marker_count=2,.marker_page={0,1},.legacy=legacy,
        .qualified=m!=NULL || onfi_model || oem_model};
    for (unsigned i=0; i<bytes; ++i) g->id[i] = id[i];
    if (onfi) for (unsigned i=0; i<20; ++i) g->model[i] = onfi[44+i];
    for (unsigned i=0; m && !onfi_model && i<20 && m->name[i]; ++i) {
        if (onfi && g->model[i]!=(uint8_t)m->name[i]) return false;
        g->model[i] = m->name[i];
    }
    if (onfi_model) {
        bool crc_valid;
        if (!parameter_matches(g,onfi,&crc_valid)) return false;
    }
    if (legacy && !g->model[0]) {
        g->model[0]='O'; g->model[1]='E'; g->model[2]='M';
    }
    return g->model[0]!=0;
}

static bool model_geometry(const NandProfile *g)
{
    const NandModel *m = nand_model(g->id,g->id_bytes);
    unsigned vendor = g->id[0];
    if (!m || !g->legacy) return (g->id_bytes==5u || (vendor==0x98u && g->id_bytes==8u)) &&
        nand_recognized(vendor,g->id[1]) &&
        (!g->legacy || ((g->id[3]&3u)==1u &&
            ((g->id[3]>>4)&3u)==1u && !(g->id[3]&0x40u))) &&
        g->page_bytes==2048u &&
        (g->legacy ? (g->spare_bytes==64u && g->ecc_bits==4u) :
         (g->spare_bytes>=64u && g->spare_bytes<=128u &&
          g->ecc_bits && g->ecc_bits<=8u)) &&
        g->blocks==(g->id[1]==0xdc ? 4096u : 2048u) &&
        g->ecc_step==((vendor==0xad || vendor==0xec) ? 528u : 512u) &&
        g->marker_count==2u && !g->marker_byte &&
        !g->marker_page[0] && g->marker_page[1]==1u;
    bool large = m->spare>128;
    return g->page_bytes==(large ? 4096 : 2048) &&
        g->blocks==(g->id[1]==0xdc && !large ? 4096 : 2048) &&
        g->legacy==!g->parameter_copies &&
        g->ecc_step==(vendor==0xec || vendor==0xad ? 528 : 512) &&
        g->spare_bytes==m->spare && g->ecc_bits==m->ecc &&
        g->marker_count==2 && !g->marker_byte && !g->marker_page[0] && g->marker_page[1]==1;
}

NandBackend nand_backend(const NandProfile *g, const NandEvidence *d)
{
    if (!g || !d || !g->qualified || !nand_recognized(g->id[0],g->id[1]) ||
        g->id_bytes < 5 || g->id_bytes > 8 ||
        d->id_bytes != g->id_bytes || !g->model[0] || !d->vendor_match ||
        g->ce || g->rb || g->address_cycles != 0x23 || !g->min_mv ||
        d->millivolts < g->min_mv || d->millivolts > g->max_mv ||
        !d->features_verified || !d->internal_ecc_off || !d->oob_verified ||
        (!d->markers_raw && !d->factory_list_only) ||
        !g->marker_count || g->marker_count > 3 || g->marker_byte >= g->spare_bytes ||
        !g->ecc_bits || g->ecc_bits > 8 || (g->ecc_step != 512 && g->ecc_step != 528) ||
        (g->page_bytes != 2048 && g->page_bytes != 4096) ||
        g->blocks > MAX_BLOCKS || g->blocks * (uint32_t)g->page_bytes !=
            (g->id[1] == 0xda ? 1u << 22 : 1u << 23)) return NO_WRITE;
    for (unsigned i=0; i<g->id_bytes; ++i) if (g->id[i] != d->id[i]) return NO_WRITE;
    for (unsigned i=0; i<20; ++i) if (g->model[i] != d->model[i]) return NO_WRITE;
    for (unsigned i=0; i<g->marker_count; ++i)
        if (g->marker_page[i] >= NAND_BLOCK_PAGES ||
            (i && g->marker_page[i-1] >= g->marker_page[i])) return NO_WRITE;
    if (!model_geometry(g) ||
        (g->id[0] == 0x2c && (d->feature_90 & 8u))) return NO_WRITE;
    if (g->legacy) {
        if (g->parameter_copies || d->parameter_bytes) return NO_WRITE;
    } else {
        if (!d->parameters || g->parameter_copies < 3 ||
            d->parameter_bytes != 256u * g->parameter_copies) return NO_WRITE;
        bool valid = false;
        for (unsigned i=0; i<g->parameter_copies; ++i) {
            bool crc_valid;
            bool matched = parameter_matches(g,d->parameters+i*256u,&crc_valid);
            if (crc_valid && !matched) return NO_WRITE;
            valid |= matched;
        }
        if (!valid) return NO_WRITE;
    }
    return g->page_bytes == 2048 && g->spare_bytes >= 64 && g->spare_bytes <= 128 ?
        NFC_2K : NEED_PAGE_ADAPTER;
}

typedef struct {
    uint16_t sector, stride;
} VirtualPagePair;

static __attribute__((unused)) bool virtual_pages(VirtualPagePair *pair, const NandProfile *g, unsigned stride,
                          unsigned ecc_covered)
{
    if (!g || g->page_bytes!=4096 || (g->spare_bytes!=224 && g->spare_bytes!=256) ||
        g->marker_byte || (stride!=2304 && stride!=4096)) return false;
    unsigned bytes=(4096+g->spare_bytes)/2u;
    if (ecc_covered<2056u || ecc_covered>bytes-60u) return false;
    *pair = (VirtualPagePair){bytes,stride};
    return true;
}

static __attribute__((unused)) unsigned virtual_offset(const VirtualPagePair *pair, unsigned column)
{
    return column<pair->sector ? column : pair->stride+column-pair->sector;
}

// Keep physical columns 0, 2048 and 4096 erased, including the OEM marker.
// Each displaced word must still be covered by that virtual page's ECC.
static __attribute__((unused)) void virtual_transfer(const VirtualPagePair *pair, volatile uint32_t *sram,
                             int32_t *pcm, bool write)
{
    for (unsigned v=0; v<2; ++v) {
        volatile uint32_t *buf = sram+v*(pair->stride/4u);
        unsigned hole = v ? (4096u-pair->sector)/4u : 0u;
        if (write) {
            for (unsigned i=0; i<PAGE_WORDS; ++i) buf[i] = (uint32_t)pcm[i];
            for (unsigned i=PAGE_WORDS; i<pair->sector/4u; ++i) buf[i] = UINT32_MAX;
            buf[PAGE_WORDS+1] = (uint32_t)pcm[hole];
            buf[hole] = UINT32_MAX;
        } else {
            for (unsigned i=0; i<PAGE_WORDS; ++i) pcm[i] = (int32_t)buf[i];
            pcm[hole] = (int32_t)buf[PAGE_WORDS+1];
        }
        pcm += PAGE_WORDS;
    }
}

typedef struct {
    bool (*start)(uint32_t, int32_t *, unsigned, bool);
    int (*poll)(void);
    int32_t *buffer, *target;
    uint32_t row, words, blocks;
    bool write, checking, busy, verify_write, program_status_checked;
    bool direct_buffer, active_direct;
} PageAdapter;

bool adapter_start(PageAdapter *a, uint32_t row, int32_t *data, bool write)
{
    if (!a || a->busy || !a->start || !a->poll || !a->buffer || !data ||
        (a->words != PAGE_WORDS && a->words != 2*PAGE_WORDS) ||
        a->blocks > MAX_BLOCKS || row >= a->blocks*NAND_BLOCK_PAGES ||
        (write && (row < NAND_BLOCK_PAGES || row/NAND_BLOCK_PAGES == a->blocks/2u))) return false;
    a->target = data;
    a->write = write;
    a->checking = false;
    a->row = row;
    a->active_direct = a->direct_buffer &&
        !a->verify_write && !((uintptr_t)data & 31u);
    if (write && !a->active_direct) {
        for (unsigned i=0; i<a->words; ++i) a->buffer[i] = data[i];
    }
    a->busy = a->start(row,a->active_direct ? data : a->buffer,a->words,write);
    return a->busy;
}

int adapter_poll(PageAdapter *a)
{
    if (!a || !a->busy) return -1;
    int result = a->poll();
    if (!result) return 0;
    a->busy = false;
    if (result != 1) {
        if (result == PAGE_ECC_FAILURE)
            return a->checking ? PAGE_VERIFY_FAILURE : PAGE_ECC_FAILURE;
        return result == PAGE_PROGRAM_FAILURE && a->write && !a->checking ? result : -1;
    }
    if (a->write && !a->checking && a->verify_write) {
        a->checking = true;
        a->busy = a->start(a->row,a->buffer,a->words,false);
        return a->busy ? PAGE_VERIFY_STARTED : -1;
    }
    if (a->checking) {
        for (unsigned i=0; i<a->words; ++i)
            if (a->buffer[i] != a->target[i]) return PAGE_VERIFY_FAILURE;
    } else if (!a->write && !a->active_direct) {
        for (unsigned i=0; i<a->words; ++i) a->target[i] = a->buffer[i];
    }
    return 1;
}

enum { FADE_FRAMES = 144 };
static const int32_t fade_gain[FADE_FRAMES] = {
    0, 259103, 1036302, 2331207, 4143197, 6471425, 9314719, 12671766,
    16540875, 20920211, 25807716, 31200927, 37097356, 43494031, 50388002, 57775794,
    65653912, 74018648, 82865783, 92191240, 101990314, 112258491, 122990591, 134181544,
    145826076, 157918317, 170452692, 183422879, 196822753, 210645999, 224885646, 239535130,
    254587062, 270034506, 285869670, 302085078, 318673086, 335625327, 352933989, 370590343,
    388586249, 406912632, 425560841, 444522083, 463786795, 483346099, 503190130, 523309740,
    543694784, 564335639, 585222573, 606345051, 627693221, 649256666, 671024979, 692987653,
    715134089, 737453477, 759935288, 782568549, 805342339, 828245665, 851267474, 874396530,
    897621920, 920932310, 944316450, 967763053, 991260806, 1014798365, 1038364244, 1061947326,
    1085536099, 1109119181, 1132685188, 1156222748, 1179720373, 1203166977, 1226551118, 1249861508,
    1273086899, 1296216081, 1319237890, 1342141093, 1364914884, 1387548147, 1410029959, 1432349469,
    1454495906, 1476458463, 1498226777, 1519790224, 1541138396, 1562260990, 1583147812, 1603788782,
    1624173826, 1644293329, 1664137469, 1683696669, 1702961436, 1721922578, 1740570892, 1758897326,
    1776893137, 1794549588, 1811858159, 1828810449, 1845398370, 1861613870, 1877449079, 1892896441,
    1907948458, 1922597826, 1936837554, 1950660729, 1964060644, 1977030904, 1989565214, 2001657523,
    2013301965, 2024492983, 2035225128, 2045493238, 2055292369, 2064617766, 2073464953, 2081829637,
    2089707792, 2097095626, 2103989553, 2110386266, 2116282659, 2121675896, 2126563377, 2130942739,
    2134811869, 2138168899, 2141012208, 2143340427, 2145152430, 2146447342, 2147224540, 2147483647,
};

#include "ditto_pcm_lossless.c"
#include "ditto_flexnvm.c"

enum {
    GROUP_PAGES = 4, GROUP_FRAMES = PAGE_WORDS * GROUP_PAGES,
    MAX_FRAMES = 46875 * 300, GROUP_COUNT = (MAX_FRAMES + GROUP_FRAMES - 1) / GROUP_FRAMES,
    VERSIONS = 3, READ_VOICES = 2, READ_AHEAD = 2, READ_RING = 4, WRITE_BUFFERS = 2,
    JOB_COUNT = 16, CACHE_FRAMES = 4096,
    CACHE_GROUPS = CACHE_FRAMES/GROUP_FRAMES, MAX_RUNS = 1280, MAX_EXTRAS = 192
};

enum { SWAP_IDLE, SWAP_READING, SWAP_READY };

typedef struct {
    uint16_t first, count;
    uint32_t code;
} PcmRun;

typedef struct {
    uint16_t first;
    uint8_t kind, count;
    uint32_t value;
} PcmExtra;

typedef struct {
    DittoPcmEncoding fmt;
    DittoPcmLocator base;
    DittoPcmCowMap cow;
    int32_t bias;
    uint32_t wide_sample;
    uint16_t scales;
    uint8_t shift;
} PcmExtent;

typedef struct {
    uint32_t group, epoch;
    uint32_t tag[VERSIONS];
    _Atomic uint8_t valid;
    uint8_t alias[VERSIONS];
    uint16_t scales[READ_VOICES];
    int32_t bias[READ_VOICES];
    uint32_t wide_sample[READ_VOICES];
    int32_t *pcm[READ_VOICES];
    bool short_tail;
} ReadPage;

typedef enum { RESET_MAPS, CLONE_MAP, DROP_MAP, WRITE_GROUP, WRITE_TAIL, WRITE_CACHE, SAVE_PAIR, SAVE_MODE, REWIND } JobKind;
typedef struct {
    JobKind kind;
    uint32_t a, b, value, peak, alternate_peak, mask;
} MediaJob;

typedef struct {
    bool (*start)(uint32_t);
    int (*poll)(void);
    uint32_t timeout;
} BlockRecycler;

typedef struct {
    int32_t low[CACHE_FRAMES];
    int8_t high[CACHE_FRAMES];
} CachedPcm;

typedef struct {
    _Alignas(32) int32_t dma[2*PAGE_WORDS];
    union {
        struct {
            int32_t read_data[READ_AHEAD][READ_VOICES][GROUP_FRAMES];
            ReadPage read[READ_RING];
            int32_t tail_data[READ_VOICES][PAGE_WORDS];
            PcmRun runs[VERSIONS][MAX_RUNS];
        };
        CachedPcm cache[VERSIONS];
    };
    PcmRun first[VERSIONS][CACHE_GROUPS];
    PcmExtra extra[VERSIONS][MAX_EXTRAS];
    uint16_t run_count[VERSIONS], extra_count[VERSIONS];
    PagePort port;
    PageRegion pool;
    _Atomic uint32_t cache_writes[VERSIONS];
    uint32_t protected[BLOCK_WORDS], permitted[BLOCK_WORDS], quarantined[BLOCK_WORDS], blocks;
    uint32_t live[BLOCK_WORDS], owned[BLOCK_WORDS], block_cursor, groups, length;
    uint16_t scanned;
    _Atomic uint32_t priority, ready, requested;
    uint32_t epoch, warmup, read_order[READ_VOICES];
    uint32_t queued, stop_left, ramp;
    bool resuming, refresh, stalled, retry_event, deferred_begin;
    _Atomic bool resetting_maps;
    _Atomic uint8_t swapping;
    SwitchEvent deferred;
    uint32_t deferred_frame;
    ProbeStatus (*claim)(uint32_t);
    ProbeStatus (*warm_claim)(uint32_t);
    bool (*warm_busy)(void);
    uint8_t warm_at;
    const BlockRecycler *recycler;
    _Atomic uint32_t produced, consumed;
    uint32_t active_read, next_group, voice, next_bank;
    int32_t tail_low[PAGE_WORDS];
    int8_t tail_high[PAGE_WORDS];
    _Atomic bool tail_busy;
    int64_t history[HISTORY_FRAMES];
    int32_t buffer[WRITE_BUFFERS][GROUP_FRAMES];
    int8_t high[WRITE_BUFFERS][GROUP_FRAMES];
    uint8_t changes[CACHE_GROUPS], dirty_mask;
    MediaJob job[JOB_COUNT];
    _Atomic uint32_t sent, done, drained;
    uint32_t filled;
    uint32_t current, alternate, trial, serial, peak[VERSIONS];
    _Atomic uint32_t tags[VERSIONS];
    uint32_t dirty, monitor, rejected, trial_frames;
    _Atomic uint32_t underruns;
    _Atomic bool pinned;
    uint32_t tail;
    _Atomic uint32_t editing;
    const int32_t *source[VERSIONS];
    uint16_t scales[VERSIONS];
    int32_t bias[VERSIONS];
    uint32_t wide_sample[VERSIONS];
    uint32_t pass_peak, sum_saturations;
    int64_t prior_sample;
    bool native4k;
    _Atomic bool saving;
    bool pending, failed, active, full_pass, audition, commit_deferred;
    bool trial_changed, hold_possible;
    bool (*quarantine)(uint32_t);
    bool (*reserve_row)(uint32_t);
    _Atomic unsigned unreadable, led_pulse;
    _Atomic bool single_tap;
    uint32_t configuration_deadline;
    uint8_t configuration_clicks;
    bool configuration_active, ignore_until_release, configuration_held;
    _Atomic bool readonly;
    _Atomic unsigned unsaved;
} PagedLoop;

_Static_assert(offsetof(PagedLoop,dma)==0, "NFC DMA scratch first");
_Static_assert(READ_VOICES == 2 && VERSIONS == 3, "Two active PCM voices");
_Static_assert(sizeof(CachedPcm) <= sizeof(((PagedLoop *)0)->read_data), "REC cache");
_Static_assert(sizeof(PcmRun)==8 && sizeof(PcmExtra)==8 && CACHE_GROUPS==2, "Map layout");
_Static_assert(offsetof(PagedLoop,read_data)==offsetof(PagedLoop,cache) &&
    sizeof(((PagedLoop *)0)->read_data[0])==sizeof(((CachedPcm *)0)->low), "REC prefix");

static uint32_t group_count(uint32_t length)
{
    return (length + GROUP_FRAMES - 1) / GROUP_FRAMES;
}

static bool marked(const uint32_t *bits, unsigned block)
{
    return (bits[block / 32] & (1u << (block % 32))) != 0;
}

static void mark(uint32_t *bits, unsigned block)
{
    bits[block / 32] |= 1u << (block % 32);
}

static unsigned oem_pool(uint32_t *allowed, const uint32_t *bad, unsigned blocks,
                         const uint32_t *log, unsigned words, const SavedLoop *saved)
{
    for (unsigned i=0; i<BLOCK_WORDS; ++i) allowed[i] = 0;
    for (unsigned b=1; b<blocks; ++b)
        if (b!=blocks/2u && !marked(bad,b)) mark(allowed,b);
    for (unsigned i=0; i<words; ++i) {
        unsigned b = log[i]&65535u, state = (log[i]>>16)&255u;
        if (b==65535u) break;
        if (!b || b>=blocks || b==blocks/2u || marked(bad,b)) continue;
        if (state==0 || state==255) mark(allowed,b);
        else allowed[b/32] &= ~(1u<<(b%32));
    }
    if (saved) {
        unsigned b = (saved->position&65535u)+(saved->position>>24)*(blocks/2u);
        if (b<blocks) allowed[b/32] &= ~(1u<<(b%32));
    }
    unsigned count = 0;
    for (unsigned i=0; i<BLOCK_WORDS; ++i) count += __builtin_popcount(allowed[i]);
    return count;
}

bool nand_exclusions(const NandProfile *g, const NandEvidence *d,
                     const uint32_t *factory, uint32_t bad[BLOCK_WORDS])
{
    if (!g || !d || !factory || !bad || !g->blocks || g->blocks > MAX_BLOCKS ||
        !g->marker_count || g->marker_count > 3 ||
        (!d->markers_raw && !d->factory_list_only) ||
        !d->retired || d->retired_words != (g->blocks+31u)/32 ||
        factory[0] != 0x7ced1770u) return false;
    bool compact = d->marker_bad && d->marker_bad_words == (g->blocks+31u)/32;
    bool expanded = d->markers && d->marker_bytes == (size_t)g->blocks*g->marker_count;
    if (d->factory_list_only ? compact || expanded : compact == expanded) return false;
    for (unsigned i=0; i<BLOCK_WORDS; ++i) bad[i] = 0;
    mark(bad,0);
    bool end = false;
    for (unsigned i=1; i<PAGE_WORDS; ++i) {
        uint32_t block = factory[i];
        if (!block) end = true;
        else {
            if (end || block >= g->blocks || marked(bad,block)) return false;
            mark(bad,block);
        }
    }
    mark(bad,g->blocks/2u);
    for (unsigned b=0; b<g->blocks; ++b) {
        if (marked(d->retired,b) || (compact && marked(d->marker_bad,b))) mark(bad,b);
        if (expanded) for (unsigned i=0; i<g->marker_count; ++i)
            if (d->markers[b*g->marker_count+i] != 0xff) mark(bad,b);
    }
    return true;
}

static bool paged_init_pool(PagedLoop *p, Looper *engine, PageRegion pool, unsigned blocks,
                bool native4k, const uint32_t *allowed, const uint32_t *bad, PagePort port,
                uint32_t limit, uint32_t rate, uint32_t debounce)
{
    unsigned groups_per_block = NAND_BLOCK_PAGES / (GROUP_PAGES >> native4k);
    unsigned groups_per_version = (group_count(limit) + groups_per_block - 1u) / groups_per_block;
    if (!port.start || !port.poll || !port.timeout || !limit || limit > MAX_FRAMES ||
        (!!pool.blocks == !!allowed) || !bad || !blocks || blocks > MAX_BLOCKS || pool.count >= blocks ||
        pool.count < VERSIONS * groups_per_version + 1 ||
        debounce > HISTORY_FRAMES) return false;
    *engine = (Looper){ .transport.limit = limit };
    if (!footswitch_initialize(&engine->pedal,rate,debounce,debounce)) return false;
    ditto_custom_audio_initialize(&engine->audio);
    *p = (PagedLoop){ .port = port, .pool = pool, .blocks = blocks, .alternate = 1, .trial = 2,
                      .priority = 0x210, .native4k = native4k, .warm_at = 16 };
    unsigned count = 0;
    for (unsigned i=0; i<(allowed ? blocks : pool.count); ++i) {
        if (allowed && !marked(allowed,i)) continue;
        unsigned b = allowed ? i : pool.blocks[i];
        if (!b || b == blocks/2u || b >= p->blocks || marked(bad,b) || marked(p->permitted,b)) return false;
        mark(p->permitted,b);
        ++count;
    }
    return count == pool.count;
}

bool paged_init_geometry(PagedLoop *p, Looper *engine, PageRegion pool, unsigned blocks,
                const uint32_t *bad, PagePort port, uint32_t limit,
                uint32_t rate, uint32_t debounce)
{
    return paged_init_pool(p,engine,pool,blocks,false,NULL,bad,port,limit,rate,debounce);
}

bool paged_init(PagedLoop *p, Looper *engine, PageRegion pool,
                const uint32_t bad[64], PagePort port, uint32_t limit,
                uint32_t rate, uint32_t debounce)
{
    return paged_init_geometry(p,engine,pool,NAND_BLOCKS,bad,port,limit,rate,debounce);
}

static unsigned job_space(PagedLoop *p)
{
    unsigned used = p->queued - atomic_load_explicit(&p->done,memory_order_acquire);
    return used < JOB_COUNT ? JOB_COUNT-used : 0;
}

static void stage_job(PagedLoop *p, MediaJob job)
{
    p->job[p->queued++ % JOB_COUNT] = job;
}

static void request_reader(PagedLoop *p, uint32_t page, bool stopped)
{
    uint32_t generation = atomic_fetch_add_explicit(&p->requested,1u,memory_order_relaxed)+1u;
    stage_job(p,(MediaJob){.kind=REWIND,.a=page,.b=stopped,.value=generation});
    p->refresh = true;
}

static void publish_group(PagedLoop *p, uint32_t index, uint32_t frames, uint32_t addition)
{
    bool short_tail = p->dirty_mask && frames <= PAGE_WORDS;
    stage_job(p,(MediaJob){ .kind=short_tail ? WRITE_TAIL : WRITE_GROUP,
                         .a=p->dirty-1, .b=index, .value=frames,
                         .peak=addition, .mask=p->dirty_mask });
    if (short_tail) p->tail_busy = true;
    else ++p->filled;
    p->dirty_mask = 0;
    p->dirty = 0;
}

static void save_pair(PagedLoop *p, Transport *t)
{
    unsigned a = p->current, b = p->alternate;
    atomic_fetch_add_explicit(&p->unsaved,1,memory_order_relaxed);
    stage_job(p,(MediaJob){SAVE_PAIR,a,b,t->length | (t->can_undo << 24) |
                         (t->can_redo << 25),p->peak[a],p->peak[b],0});
    p->saving = false;
}

// Peak metadata remains compatible with older readers and PCM packing.
static uint32_t sample_peak(int64_t sample)
{
    return sample < 0 ? (uint32_t)-(sample >> 8) : (uint32_t)((sample >> 8) + 1);
}

static int64_t wide_pcm(int32_t low, int8_t high)
{
    return (int64_t)high * INT64_C(4294967296) + (uint32_t)low;
}

static int64_t cached_pcm(const CachedPcm *c, unsigned index)
{
    return wide_pcm(c->low[index],c->high[index]);
}

static void prefer_current(PagedLoop *p)
{
    unsigned second = p->pending ? p->trial : p->alternate;
    unsigned third = p->pending && p->hold_possible ? p->alternate : p->current;
    atomic_store_explicit(&p->priority,p->current | (second<<4) | (third<<8) |
                          (p->pending<<12),memory_order_release);
    p->refresh = true;
}

static void paged_action(PagedLoop *p, Looper *e, LoopAction action)
{
    Transport *t = &e->transport;
    unsigned previous = p->current;
    switch (action) {
    case LOOP_BEGIN:
        p->current = 0;
        p->alternate = 1;
        p->trial = 2;
        p->tags[0] = p->tags[1] = p->tags[2] = 0;
        p->peak[0] = p->peak[1] = 0;
        p->dirty_mask = 0;
        p->monitor = 0;
        p->stalled = p->resuming = false;
        atomic_store_explicit(&p->resetting_maps,true,memory_order_release);
        stage_job(p,(MediaJob){.kind=RESET_MAPS});
        break;
    case LOOP_CLOSE:
        if (p->dirty) publish_group(p,t->length/GROUP_FRAMES,t->length%GROUP_FRAMES,0);
        p->monitor = 0;
        p->pinned = t->length>CACHE_FRAMES;
        save_pair(p,t);
        break;
    case DUB_BEGIN:
        p->pending = true;
        p->trial_changed = false;
        p->hold_possible = true;
        p->trial_frames = p->pass_peak = 0;
        p->full_pass = p->audition = false;
        p->source[p->trial] = p->source[previous];
        p->tags[p->trial] = ++p->serial;
        p->peak[p->trial] = p->peak[previous];
        p->changes[0] = p->changes[1] = 0;
        stage_job(p,(MediaJob){.kind=CLONE_MAP,.a=p->trial,.b=previous,.value=p->serial});
        break;
    case DUB_FINISH:
        p->hold_possible = true;
        break;
    case DUB_COMMIT:
        if (!p->pending) break;
        p->commit_deferred = false;
        p->current = p->trial;
        p->trial = p->alternate;
        if (t->length <= CACHE_FRAMES) {
            unsigned count = group_count(t->length), writes = 0;
            for (unsigned i=0; i<count; ++i) {
                if (!p->changes[i]) continue;
                unsigned n = t->length - i*GROUP_FRAMES;
                stage_job(p,(MediaJob){.kind=WRITE_CACHE,.a=p->current,.b=i,
                    .value=n > GROUP_FRAMES ? GROUP_FRAMES : n,.peak=previous,
                    .alternate_peak=atomic_load_explicit(&p->tags[previous],memory_order_relaxed),
                    .mask=p->changes[i]});
                ++writes;
            }
            atomic_store_explicit(&p->cache_writes[p->current],writes,memory_order_relaxed);
        }
        stage_job(p,(MediaJob){.kind=DROP_MAP,.a=p->trial});
        p->alternate = previous;
        p->pending = false;
        p->saving = true;
        break;
    case DUB_UNDO:
    case DUB_REDO:
        p->current = p->alternate;
        p->alternate = previous;
        p->saving = !p->readonly;
        e->switch_fade = FADE_FRAMES;
        p->led_pulse = 340;
        break;
    case LOOP_HALT:
        p->swapping = SWAP_IDLE;
        if (t->press_mode == LOOP_RECORD) {
            if (p->dirty) publish_group(p,t->length/GROUP_FRAMES,t->length%GROUP_FRAMES,0);
            save_pair(p,t);
        }
        p->resuming = false;
        if (e->playing && !p->stalled) {
            p->stop_left = FADE_FRAMES - p->ramp;
            p->tail = t->phase + 1;
        } else if (!p->tail && t->length > CACHE_FRAMES) request_reader(p,0,false);
        p->stalled = false;
        t->phase = 0;
        break;
    case LOOP_CLEAR:
        p->swapping = SWAP_IDLE;
        p->commit_deferred = p->pending = p->saving = false;
        p->editing = p->dirty = p->tail = p->stop_left = 0;
        p->pinned = false;
        p->dirty_mask = 0;
        p->resuming = p->stalled = false;
        atomic_store_explicit(&p->resetting_maps,true,memory_order_release);
        stage_job(p,(MediaJob){.kind=RESET_MAPS});
        save_pair(p,t);
        if (atomic_load_explicit(&p->single_tap,memory_order_relaxed)) p->led_pulse = 2003;
        break;
    default:
        break;
    }
    if (action == DUB_CANCEL || action == DUB_UNDO || action == DUB_REDO ||
        action == LOOP_HALT) {
        if (p->pending) {
            if (action == DUB_CANCEL && t->press_mode == LOOP_DUB && p->trial_changed)
                p->led_pulse = 340;
            p->dirty = 0;
            p->dirty_mask = 0;
            stage_job(p,(MediaJob){.kind=DROP_MAP,.a=p->trial});
        }
        p->commit_deferred = p->pending = false;
        if (!p->dirty) p->editing = 0;
    }
    if (action == LOOP_RESUME) p->monitor = 0;
    if (action != LOOP_IDLE) prefer_current(p);
    if (p->saving && !p->dirty) save_pair(p,t);
}

static __attribute__((section(".ramcode"),noinline)) bool page_sources(PagedLoop *p, uint32_t phase)
{
    unsigned read = atomic_load_explicit(&p->consumed,memory_order_relaxed);
    if (read == atomic_load_explicit(&p->produced,memory_order_acquire)) return false;
    ReadPage *r = &p->read[read % READ_RING];
    if (r->group != phase / GROUP_FRAMES ||
        r->epoch != atomic_load_explicit(&p->requested,memory_order_relaxed)) return false;
    unsigned valid = atomic_load_explicit(&r->valid,memory_order_acquire);
    for (unsigned v=0; v<VERSIONS; ++v) {
        p->source[v] = NULL;
        if (!(valid & (1u<<v)) ||
            r->tag[v]!=atomic_load_explicit(&p->tags[v],memory_order_relaxed)) continue;
        p->source[v] = r->pcm[r->alias[v]];
        p->scales[v] = r->scales[r->alias[v]];
        p->bias[v] = r->bias[r->alias[v]];
        p->wide_sample[v] = r->wide_sample[r->alias[v]];
    }
    if (p->pending && !p->source[p->trial] && !p->full_pass &&
        p->trial_frames + HISTORY_FRAMES < p->length) {
        p->source[p->trial] = p->source[p->current];
        p->scales[p->trial] = p->scales[p->current];
        p->bias[p->trial] = p->bias[p->current];
        p->wide_sample[p->trial] = p->wide_sample[p->current];
    }
    p->active_read = read;
    p->refresh = false;
    return true;
}

static bool reader_ready(PagedLoop *p)
{
    return !p->tail && atomic_load_explicit(&p->ready,memory_order_acquire) ==
        atomic_load_explicit(&p->requested,memory_order_relaxed);
}

static bool can_commit(PagedLoop *p, const Transport *t)
{
    if (t->length > CACHE_FRAMES) return job_space(p) >= 4;
    if (!p->full_pass ||
        atomic_load_explicit(&p->cache_writes[p->trial],memory_order_acquire) ||
        atomic_load_explicit(&p->cache_writes[p->alternate],memory_order_acquire))
        return false;
    unsigned writes = 0;
    for (unsigned i=0; i<group_count(t->length); ++i)
        writes += p->changes[i] != 0;
    return job_space(p) >= writes + 2u;
}

static void paged_event(PagedLoop *p, Looper *e, SwitchEvent event, uint32_t frame)
{
    // A deferred HOLD must never be replayed against a later press_mode.
    // In particular, its release must not commit an aborted DUB or resume STOP.
    if (p->retry_event && !p->deferred_begin) {
        if (event == SWITCH_PRESS || event == SWITCH_DOUBLE) p->ignore_until_release = true;
        if (event != SWITCH_RELEASE) ++p->rejected;
        return;
    }
    if (p->deferred_begin && event == SWITCH_RELEASE) {
        p->retry_event = p->deferred_begin = false;
        ++p->rejected;
        return;
    }
    Transport *t = &e->transport, next = *t;
    LoopAction action = transport_event(&next,event,frame,
        atomic_load_explicit(&p->single_tap,memory_order_relaxed));
    if (action == LOOP_HALT && next.press_mode != LOOP_RECORD) next.phase = t->phase;
    if ((action == LOOP_BEGIN || action == LOOP_CLEAR || action == DUB_BEGIN) &&
        (p->readonly || atomic_load_explicit(&p->unsaved,memory_order_acquire))) {
        t->press_mode = action == LOOP_CLEAR ? LOOP_EMPTY : t->mode;
        t->second = false;
        if ((t->mode == LOOP_EMPTY || t->mode == LOOP_STOP) && !p->tail &&
            job_space(p) == JOB_COUNT) request_reader(p,0,true);
        ++p->rejected;
        return;
    }
    if ((action == DUB_UNDO || action == DUB_REDO) &&
        (atomic_load_explicit(&p->unreadable,memory_order_acquire) & (1u << p->alternate))) {
        next.can_undo = t->can_undo;
        next.can_redo = t->can_redo;
        action = DUB_CANCEL;
        ++p->rejected;
    }
    if (action == DUB_BEGIN && atomic_load_explicit(&p->resetting_maps,memory_order_acquire)) {
        // The hold still belongs to PLAY while the map job is pending.
        // A stale STOP origin here would turn that hold into CLEAR.
        t->press_mode = LOOP_PLAY;
        t->second = false;
        if (!p->retry_event) {
            p->retry_event = p->deferred_begin = true;
            p->deferred = event;
            p->deferred_frame = frame;
        } else ++p->rejected;
        return;
    }
    if (action == DUB_COMMIT && !p->trial_changed) {
        next.can_undo = t->can_undo;
        next.can_redo = t->can_redo;
        p->audition = false;
        action = DUB_CANCEL;
    }
    if (action == DUB_COMMIT && !can_commit(p,t)) {
        p->commit_deferred = true;
        return;
    }
    if (action == LOOP_RESUME && !reader_ready(p)) {
        t->press_mode = LOOP_STOP;
        t->second = false;
        p->resuming = true;
        return;
    }
    if (action == LOOP_BEGIN && (job_space(p) != JOB_COUNT || p->filled != p->drained ||
        p->cache_writes[0] || p->cache_writes[1] || p->cache_writes[2])) {
        ++p->rejected;
        return;
    }
    if (action == DUB_BEGIN && (p->pending || p->dirty || p->stalled || p->swapping || job_space(p) < 6 ||
        (t->length <= CACHE_FRAMES ?
            atomic_load_explicit(&p->cache_writes[p->trial],memory_order_acquire) != 0 :
            p->monitor < e->pedal.press_frames-1 || p->filled - p->drained >= WRITE_BUFFERS))) {
        t->press_mode = LOOP_PLAY;
        t->second = false;
        ++p->rejected;
        return;
    }
    if (action != LOOP_IDLE && action != DUB_COMMIT && action != DUB_FINISH &&
        job_space(p) < 3) {
        if (action == LOOP_CLEAR || action == LOOP_HALT || action == DUB_CANCEL ||
            action == DUB_UNDO || action == DUB_REDO) {
            if (!p->retry_event || p->deferred_begin) {
                p->retry_event = true;
                p->deferred_begin = false;
                p->deferred = event;
                p->deferred_frame = frame;
            } else ++p->rejected;
        } else ++p->rejected;
        return;
    }
    if (action != LOOP_IDLE && p->deferred_begin) {
        p->retry_event = false;
        p->deferred_begin = false;
    }
    if ((action == DUB_UNDO || action == DUB_REDO) && t->length>CACHE_FRAMES) {
        next.can_undo = t->can_undo;
        next.can_redo = t->can_redo;
        *t = next;
        paged_action(p,e,DUB_CANCEL);
        atomic_store_explicit(&p->swapping,SWAP_READING,memory_order_release);
        return;
    }
    *t = next;
    paged_action(p,e,action);
    if (event == SWITCH_RELEASE && p->pending && t->mode == LOOP_DUB) {
        p->audition = true;
        p->hold_possible = false;
        prefer_current(p);
    }
}

static unsigned sample_shift(uint16_t scales, unsigned pos)
{
    return (scales >> (4u*(pos/PAGE_WORDS))) & 15u;
}

static int64_t decoded_pcm(int32_t value, uint16_t scales, int32_t bias,
                           uint32_t wide_sample, unsigned pos)
{
    if (!(scales | (uint32_t)bias | wide_sample)) return value;
    if ((uint16_t)wide_sample==pos+1u) return wide_pcm(value,(int8_t)(wide_sample>>16));
    return (int64_t)value*(1u<<sample_shift(scales,pos))+(int64_t)bias*256;
}

static __attribute__((section(".ramcode"))) int64_t voice_sample(PagedLoop *p, unsigned v, unsigned pos)
{
    return decoded_pcm(p->source[v][pos],p->scales[v],p->bias[v],p->wide_sample[v],pos);
}

static int64_t paged_sample(PagedLoop *p, Looper *e, uint32_t frame)
{
    Transport *t = &e->transport;
    bool base = t->mode == LOOP_RECORD;
    uint32_t phase = p->tail ? p->tail - 1 : t->phase;
    uint32_t lag = base ? 0 : e->pedal.press_frames - 1;
    if (!base && lag >= t->length) lag = t->length - 1;
    uint32_t capture = phase < lag ? phase + t->length - lag : phase - lag;
    unsigned offset = capture % GROUP_FRAMES;
    bool last = !base && capture + 1 == t->length;
    bool cached = !base && t->length <= CACHE_FRAMES;
    int64_t previous = 0, audible = 0;
    bool returning = p->pending && (p->full_pass || p->trial_frames + lag >= t->length);
    unsigned src = returning ? p->trial : p->current;
    unsigned listen = p->audition ? src : p->current;
    if (cached) {
        audible = cached_pcm(&p->cache[listen],phase);
        if (p->pending) previous = cached_pcm(&p->cache[p->full_pass ? p->trial : p->current],capture);
        if (e->switch_fade) {
            unsigned prior = p->pending ? p->current : p->alternate;
            p->prior_sample = prior == listen ? audible : cached_pcm(&p->cache[prior],phase);
        }
    } else if (!base) {
        int64_t sample;
        if (atomic_load_explicit(&p->pinned,memory_order_relaxed)) {
            sample = audible = p->cache[0].low[phase];
            if (phase+1==CACHE_FRAMES) atomic_store_explicit(&p->pinned,false,memory_order_release);
        } else {
            unsigned pos = phase % GROUP_FRAMES;
            if ((!pos || p->refresh || !p->source[src] || !p->source[listen]) && (!page_sources(p,phase) ||
                !p->source[src] || !p->source[listen])) {
                ++p->underruns;
                if (p->tail && !p->dirty) {
                    p->tail = p->stop_left = 0;
                    if (job_space(p)) request_reader(p,0,false);
                    else p->failed = true;
                    return 0;
                }
                p->stalled = true;
                if (job_space(p)) request_reader(p,phase/GROUP_FRAMES,false);
                else p->failed = true;
                return 0;
            }
            sample = voice_sample(p,src,pos);
            audible = listen == src ? sample : voice_sample(p,listen,pos);
            if (e->switch_fade) {
                unsigned prior = p->pending ? p->current : p->alternate;
                p->prior_sample = prior == listen || !p->source[prior] ?
                                  audible : voice_sample(p,prior,pos);
            }
            if (phase + 1 == t->length || pos == GROUP_FRAMES - 1) {
                uint32_t read = p->active_read;
                if (read != atomic_load_explicit(&p->produced,memory_order_acquire))
                    atomic_compare_exchange_strong_explicit(&p->consumed,&read,read+1,
                                                             memory_order_release,memory_order_relaxed);
            }
        }
        unsigned cursor = p->monitor++;
        p->history[cursor % HISTORY_FRAMES] = sample;
        previous = p->history[(cursor-lag) % HISTORY_FRAMES];
    }
    int64_t mixed = previous;
    if (base) {
        mixed = aligned_input(e,frame);
        p->dirty = 1;
        uint32_t peak = sample_peak(mixed);
        if (peak > p->peak[0]) p->peak[0] = peak;
        if (phase < CACHE_FRAMES) {
            p->cache[0].low[phase] = (int32_t)mixed;
            p->cache[0].high[phase] = (int8_t)(mixed >> 32);
        }
    } else if (t->mode == LOOP_DUB || (p->pending && !p->full_pass)) {
        if (t->mode == LOOP_DUB) {
            mixed = previous + aligned_input(e,frame);
            if ((uint32_t)(mixed >> 32) + 128u > 255u) {
                mixed = mixed < 0 ? -(INT64_C(1)<<39) : (INT64_C(1)<<39)-256;
                ++p->sum_saturations;
            }
        }
        uint32_t peak = sample_peak(mixed);
        if (peak > p->pass_peak) p->pass_peak = peak;
        if (peak > p->peak[p->trial]) p->peak[p->trial] = peak;
        unsigned bit = 1u << (offset/PAGE_WORDS);
        if (mixed != previous) p->trial_changed = true;
        if (cached) {
            p->cache[p->trial].low[capture] = (int32_t)mixed;
            p->cache[p->trial].high[capture] = (int8_t)(mixed>>32);
            if (mixed != previous) p->changes[capture/GROUP_FRAMES] |= bit;
        } else if (mixed != previous) {
            p->dirty = p->trial + 1;
            p->dirty_mask |= bit;
        }
        if (++p->trial_frames == t->length) {
            p->full_pass = true;
            p->trial_frames = 0;
            p->peak[p->trial] = p->pass_peak;
            p->pass_peak = 0;
        }
    }
    if (cached) return audible;
    if (!base) {
        if (last || offset==GROUP_FRAMES-1) p->editing = 0;
        else if ((!offset || p->trial_frames==1) && (p->pending || p->dirty)) p->editing = capture/GROUP_FRAMES+1;
    }
    // Keep the delayed playback prefix in the free capture bank before a DUB edge.
    if (!base && t->length-capture+offset <= PAGE_WORDS) {
        if (p->monitor<=lag) return audible;
        if (p->tail_busy) {
            if (p->dirty) p->failed = true;
            return audible;
        }
        p->tail_low[offset] = (int32_t)mixed;
        p->tail_high[offset] = (int8_t)(mixed>>32);
    } else {
        if (p->filled - atomic_load_explicit(&p->drained,memory_order_acquire) >= WRITE_BUFFERS) {
            if (p->dirty) p->failed = true;
            return audible;
        }
        unsigned slot = p->filled % WRITE_BUFFERS;
        p->buffer[slot][offset] = (int32_t)(uint32_t)mixed;
        if (!base) p->high[slot][offset] = (int8_t)(mixed>>32);
    }
    if (!p->dirty) return audible;
    if (last || offset == GROUP_FRAMES - 1) {
        if (job_space(p) < 1u + p->saving + !!p->tail) {
            p->failed = true;
            return audible;
        }
        publish_group(p,capture/GROUP_FRAMES,offset + 1,(uint32_t)mixed-(uint32_t)previous);
        if (p->saving) save_pair(p,t);
    }
    return audible;
}

static int32_t output_gain(int64_t sample, uint32_t gain)
{
    int64_t value = scale_audio(sample,gain);
    return value != (int32_t)value ? (value < 0 ? INT32_MIN : INT32_MAX) : (int32_t)value;
}

static int32_t crossfade(int32_t prior, int32_t target, unsigned remaining)
{
    int64_t sum = (int64_t)prior * fade_gain[remaining-1] +
                  (int64_t)target * fade_gain[FADE_FRAMES-remaining];
    return (int32_t)((sum + 0x40000000) >> 31);
}

int32_t paged_frame(PagedLoop *p, Looper *e, int32_t input, bool high, uint32_t level)
{
    Transport *t = &e->transport;
    uint32_t now = e->clock++, frame = now - (e->pedal.press_frames - 1);
    e->history[now % HISTORY_FRAMES] = input;
    SwitchEvent event = footswitch_sample(&e->pedal,now,high);
    if (p->configuration_active) {
        if (now < p->configuration_deadline) {
            if (event == SWITCH_HOLD) p->configuration_held = true;
            if (event == SWITCH_RELEASE) {
                if (p->configuration_held) {
                    p->configuration_clicks = 0;
                    p->configuration_held = false;
                } else if (++p->configuration_clicks == 5u) {
                    p->configuration_active = false;
                    e->pedal.repeat_allowed = false;
                    if (!p->readonly && !p->unsaved && job_space(p)) {
                        atomic_store_explicit(&p->single_tap,
                            !atomic_load_explicit(&p->single_tap,memory_order_relaxed),
                            memory_order_relaxed);
                        atomic_fetch_add_explicit(&p->unsaved,1,memory_order_relaxed);
                        stage_job(p,(MediaJob){.kind=SAVE_MODE});
                    } else ++p->rejected;
                }
            }
            event = SWITCH_NONE;
        } else {
            p->configuration_active = false;
            p->ignore_until_release = e->pedal.pressed || e->pedal.changing;
            e->pedal.repeat_allowed = false;
            event = SWITCH_NONE;
        }
    }
    if (p->ignore_until_release) {
        e->pedal.repeat_allowed = false;
        if (event == SWITCH_RELEASE || (!e->pedal.pressed && !e->pedal.changing))
            p->ignore_until_release = false;
        event = SWITCH_NONE;
    }
    if (atomic_load_explicit(&p->swapping,memory_order_relaxed)==SWAP_READY) {
        atomic_thread_fence(memory_order_acquire);
        if (p->unreadable & (1u<<p->alternate)) ++p->rejected;
        else {
            t->can_undo = !t->can_undo;
            t->can_redo = !t->can_redo;
            paged_action(p,e,t->can_redo ? DUB_UNDO : DUB_REDO);
        }
        atomic_store_explicit(&p->swapping,SWAP_IDLE,memory_order_release);
    }
    if (p->stalled && atomic_load_explicit(&p->ready,memory_order_acquire) ==
        atomic_load_explicit(&p->requested,memory_order_relaxed)) {
        p->stalled = false;
        p->refresh = true;
    }
    if (p->resuming && (event == SWITCH_PRESS || event == SWITCH_DOUBLE))
        p->resuming = false;
    if (p->resuming && reader_ready(p)) {
        p->resuming = false;
        t->mode = LOOP_PLAY;
        t->phase = 0;
        paged_action(p,e,LOOP_RESUME);
    }
    if (p->commit_deferred && can_commit(p,t)) paged_event(p,e,SWITCH_RELEASE,frame);
    if (p->retry_event && (!p->deferred_begin ||
        !atomic_load_explicit(&p->resetting_maps,memory_order_acquire)) && job_space(p) >= 3) {
        p->retry_event = p->deferred_begin = false;
        paged_event(p,e,p->deferred,p->deferred_frame);
    }
    if (event != SWITCH_NONE) {
        if (event == SWITCH_EXTENDED && t->mode == LOOP_EMPTY &&
            !atomic_load_explicit(&p->single_tap,memory_order_relaxed)) {
            ++e->extended_events;
            p->led_pulse = 1000;
        }
        paged_event(p,e,event,frame);
    }
    bool playing = t->mode == LOOP_PLAY || t->mode == LOOP_DUB;
    int64_t wet = 0;
    if (!p->failed && !p->stalled && (playing || p->tail || t->mode == LOOP_RECORD))
        wet = paged_sample(p,e,frame);
    if (p->failed) return ditto_custom_render_wet(&e->audio,0,false);
    if (t->mode == LOOP_RECORD && t->phase+1 == t->limit && job_space(p) < 1u + !!p->dirty) {
        p->failed = true;
        return ditto_custom_render_wet(&e->audio,0,false);
    }
    if (!p->stalled && transport_advance(t) == LOOP_CLOSE) paged_action(p,e,LOOP_CLOSE);
    bool stopping = p->stop_left && !p->stalled;
    unsigned fade = p->stop_left;
    if (p->tail && !p->stalled) {
        if (stopping) --p->stop_left;
        if (p->dirty || p->stop_left) p->tail = p->tail == t->length ? 1 : p->tail+1;
        else {
            p->tail = p->pinned = 0;
            if (t->length > CACHE_FRAMES || p->unsaved) {
                if (job_space(p)) request_reader(p,0,true);
                else p->failed = true;
            }
        }
    }
    if (p->failed) return ditto_custom_render_wet(&e->audio,0,false);
    if (p->queued != atomic_load_explicit(&p->sent,memory_order_relaxed))
        atomic_store_explicit(&p->sent,p->queued,memory_order_release);
    if (p->stalled) playing = false;
    DittoCustomAudio *audio = &e->audio;
    knob_level_step(e,level);
    if (playing != e->playing) {
        audio->transition_origin = audio->last_output;
        // Start on sample zero. Only a lost bank needs a fade to silence here.
        p->ramp = p->stalled ? FADE_FRAMES : 0;
        if (!playing) e->switch_fade = 0;
    }
    e->playing = playing;
    audio->bank_ready = true;
    // On UNDO/REDO interpolate the difference before the DAC clamp.
    // The part common to the two recordings stays at unity throughout.
    if (e->switch_fade)
        wet += scale_audio(p->prior_sample-wet,fade_gain[--e->switch_fade]);
    int64_t value = playing || stopping ? scale_audio(wet,audio->wet_level_q31) : 0;
    if (value != (int32_t)value) {
        ++audio->clipped_frames;
        value = value < 0 ? INT32_MIN : INT32_MAX;
    }
    int32_t output = (int32_t)value;
    if (stopping) output = output_gain(output,fade_gain[fade-1]);
    if (p->ramp) output = crossfade(audio->transition_origin,output,p->ramp--);
    audio->last_output = output;
    return audio->last_output;
}

typedef enum { JOURNAL_SCAN, JOURNAL_ONLINE, JOURNAL_FAULT } JournalPhase;
typedef enum { IO_NONE, IO_READ, IO_WRITE, IO_CACHE, IO_RECYCLE, IO_SWAP } Transfer;
typedef struct {
    PagedLoop *p;
    DittoFlexNvm flash;
    DittoFlashJournal log;
    DittoPcmMedia media;
    DittoPcmRowAllocator alloc;
    PcmExtent extent;
    DittoPcmUpdatePlan plan;
    ReadPage *swap_page;
    JournalPhase phase;
    Transfer io;
    MediaJob pair, saved;
    uint32_t revision, map_epoch[VERSIONS], saved_epoch[2], saved_cursor;
    uint32_t now, since, flash_since, stamp[VERSIONS], signature, read_row;
    uint32_t read_retries;
    uint32_t retired[BLOCK_WORDS];
    uint32_t header[8], length;
    unsigned slot, shift, attempts, recycling, cache_group, cache_voice;
    int32_t bias;
    uint32_t wide_sample;
    int last_status;
    uint8_t effective_mask, swap_voice;
    bool busy, planned, saving, switching, mode_write, retired_dirty, claiming, retried_read;
    uint32_t warm_owner, warm_block;
    bool warm_done;
} Journal;

enum { ROW_MASK = (1u<<18)-1, MAP_MAGIC = 0x344d5044, SWAP_MAGIC = 0x34575044,
       MODE_MAGIC = 0x34444f4du, MAP_MODE_SINGLE = 1u<<28,
       MAP_INHERIT = 0x80000000u, MAP_OVERLAYS = 0xc0000000u, MAP_OWNED = 0x8000u };

static PcmRun *run_at(PagedLoop *p, unsigned v, unsigned i)
{
    return i < CACHE_GROUPS ? &p->first[v][i] : &p->runs[v][i-CACHE_GROUPS];
}

static unsigned stride(PagedLoop *p, uint32_t code)
{
    unsigned mode = (code >> 18)&7u;
    unsigned bits = (code >> 21)&63u;
    return mode == DITTO_PCM_CONSTANT ? 0 : physical_pages((bits+7u)/8u,p->native4k);
}

// Eight independent RAW32 shifts fit in 26 bits (9^8 < 2^26).
enum { RAW_SHIFT_RUN = 1u<<31, RAW_CODE = 32u<<21 };
static const uint32_t pow9[] = {1,9,81,729,6561,59049,531441,4782969,43046721};
static const uint32_t mixed_formats[] = {
    RAW_CODE, RAW_CODE|(1u<<27), RAW_CODE|(2u<<27), RAW_CODE|(3u<<27),
    (DITTO_PCM_SIGNED24<<18)|(24u<<21), (DITTO_PCM_ALIGNED24<<18)|(24u<<21),
    (DITTO_PCM_DELTA0<<18)|(16u<<21), (DITTO_PCM_DELTA0<<18)|(8u<<21),
    DITTO_PCM_CONSTANT<<18, DITTO_PCM_DELTA2<<18,
    (DITTO_PCM_DELTA1<<18)|(7u<<21), (DITTO_PCM_DELTA2<<18)|(7u<<21),
    (DITTO_PCM_DELTA1<<18)|(15u<<21), (DITTO_PCM_DELTA2<<18)|(15u<<21),
    (DITTO_PCM_DELTA1<<18)|(23u<<21), (DITTO_PCM_DELTA2<<18)|(23u<<21),
    RAW_CODE|(4u<<27), RAW_CODE|(5u<<27), RAW_CODE|(6u<<27),
    RAW_CODE|(7u<<27), RAW_CODE|(8u<<27)
};

enum { MIXED_BASE = 9u<<27, MIXED_SHORT = 12u<<27, FORMAT_COUNT = 21 };
static const uint32_t format_offset[] = {0,0,0,1u<<14,1u<<18,1u<<21,1u<<23};
_Static_assert((1u<<23)+85766121u <= (MIXED_SHORT-MIXED_BASE)/4u, "mixed PCM capacity");

static bool mixed_run(const PcmRun *r)
{
    return r->code>=MIXED_BASE && r->code<RAW_SHIFT_RUN;
}

static uint32_t format_number(const PcmRun *r)
{
    return ((r->code-MIXED_BASE)>>18)*65536u+r->count;
}

static unsigned run_length(const PcmRun *r)
{
    if (r->code<MIXED_BASE) return r->count;
    if (r->code>=MIXED_SHORT) return (r->count&7u)+1u;
    unsigned number = format_number(r);
    return number>=format_offset[6] ? 6 : number>=format_offset[5] ? 5 :
           number>=format_offset[4] ? 4 : number>=format_offset[3] ? 3 : 2;
}

static bool unpack_formats(const PcmRun *r, uint8_t *digits)
{
    unsigned count=run_length(r);
    if (r->code<MIXED_SHORT) {
        uint32_t packed = format_number(r)-format_offset[count];
        for (unsigned i=0; i<count; ++i) {
            digits[i] = packed%FORMAT_COUNT;
            packed /= FORMAT_COUNT;
        }
        return !packed;
    }
    uint32_t packed = ((r->code>>18)&2047u)*8192u+(r->count>>3);
    for (unsigned i=0; i<count; ++i) {
        digits[i]=packed&7u;
        packed >>= 3;
    }
    return !packed;
}

static unsigned first_format(const uint8_t *digits, unsigned count)
{
    for (unsigned i=0; i<count; ++i)
        if (digits[i]!=8u && digits[i]!=9u) return mixed_formats[digits[i]];
    return 0;
}

static PcmRun packed_run(unsigned first, unsigned count, unsigned row, const uint8_t *digits)
{
    if (!first_format(digits,count)) row=0;
    if (count==1) return (PcmRun){first,1,row | mixed_formats[digits[0]]};
    uint32_t packed = 0;
    for (unsigned i=count; i; --i) {
        if (digits[i-1]>=8u) {
            packed = 0;
            for (unsigned k=count; k; --k) packed = packed*FORMAT_COUNT+digits[k-1];
            packed += format_offset[count];
            return (PcmRun){first,(uint16_t)packed,row | (MIXED_BASE+((packed>>16)<<18))};
        }
        packed = (packed<<3) | digits[i-1];
    }
    return (PcmRun){first,(uint16_t)((packed<<3)|(count-1u)),
                    row | MIXED_SHORT | ((packed>>13)<<18)};
}

static uint32_t shift_digits(const PcmRun *r)
{
    if (r->code & RAW_SHIFT_RUN) return ((r->code>>18)&8191u)*8192u+(r->count>>3);
    return (r->code>>27)*((pow9[r->count]-1u)/8u);
}

static PcmRun shifted_run(unsigned first, unsigned count, unsigned row, uint32_t digits)
{
    if (count==1) return (PcmRun){first,1,row | RAW_CODE | (digits<<27)};
    return (PcmRun){first,(uint16_t)((digits<<3)|(count-1u)),
                    row | RAW_SHIFT_RUN | ((digits>>13)<<18)};
}

static unsigned mixed_row(PagedLoop *p, unsigned row, const uint8_t *digits, unsigned count)
{
    for (unsigned i=0; i<count; ++i) {
        unsigned pages = stride(p,mixed_formats[digits[i]]);
        if (row%64u+pages>64u) row = (row+63u)&~63u;
        row += pages;
    }
    return row;
}

static unsigned aligned_row(PagedLoop *p, unsigned row, const uint8_t *digits, unsigned count)
{
    unsigned pages = stride(p,first_format(digits,count));
    return row%64u+pages>64u ? (row+63u)&~63u : row;
}

static uint32_t run_code(PagedLoop *p, const PcmRun *r, unsigned d)
{
    if (mixed_run(r)) {
        uint8_t digits[8];
        unpack_formats(r,digits);
        unsigned digit = digits[d];
        if (digit==8u || digit==9u) return mixed_formats[digit];
        unsigned row = mixed_row(p,r->code&ROW_MASK,digits,d);
        if (d) row = aligned_row(p,row,digits+d,1);
        return row | mixed_formats[digit];
    }
    if (!(r->code & RAW_SHIFT_RUN)) return r->code+d*stride(p,r->code);
    unsigned row = (r->code & ROW_MASK)+d*(4u>>p->native4k);
    unsigned shift = (shift_digits(r)/pow9[d])%9u;
    return row | RAW_CODE | (shift<<27);
}

static PcmRun slice_run(PagedLoop *p, const PcmRun *r, unsigned d, unsigned count)
{
    if (mixed_run(r)) {
        uint8_t digits[8];
        unpack_formats(r,digits);
        unsigned row = mixed_row(p,r->code&ROW_MASK,digits,d);
        return packed_run(r->first+d,count,aligned_row(p,row,digits+d,count),digits+d);
    }
    uint32_t code = run_code(p,r,d);
    if (!(r->code & RAW_SHIFT_RUN)) return (PcmRun){r->first+d,count,code};
    return shifted_run(r->first+d,count,code&ROW_MASK,(shift_digits(r)/pow9[d])%pow9[count]);
}

static unsigned find_run(PagedLoop *p, unsigned v, unsigned group)
{
    unsigned lo = 0, hi = p->run_count[v];
    while (lo < hi) {
        unsigned i = (hi+lo)/2;
        PcmRun *r = run_at(p,v,i);
        if (group >= r->first+run_length(r)) lo = i+1;
        else hi = i;
    }
    return lo;
}

static unsigned extra_step(const PcmExtra *a)
{
    return 1u+(a->kind>>3);
}

static unsigned extra_index(const PcmExtra *a, unsigned g)
{
    unsigned d = g-a->first;
    if (a->kind<8u) return d;
    unsigned step = extra_step(a);
    if (d>=step*a->count || d%step) return UINT32_MAX;
    return d/step;
}

// One record per sequential overlay run or repeated predictor seed.
static bool add_extra(PagedLoop *p, unsigned v, unsigned g, unsigned kind, uint32_t value)
{
    if (!value) return true;
    for (unsigned n=p->extra_count[v]; n; --n) {
        PcmExtra *a = &p->extra[v][n-1];
        if ((a->kind&7u)!=kind || a->count==255) continue;
        unsigned step = a->count==1 ? g-a->first : extra_step(a);
        if (!step || step>32u || a->first+a->count*step!=g) continue;
        if (kind<4 ? (a->value/64u==value/64u && a->value+a->count==value) :
                     a->value==value) {
            a->kind = kind | ((step-1u)<<3);
            ++a->count;
            return true;
        }
    }
    if (p->extra_count[v]==MAX_EXTRAS) return false;
    p->extra[v][p->extra_count[v]++] = (PcmExtra){g,kind,1,value};
    return true;
}

static void overlay_scale(PcmExtent *x, unsigned page, unsigned shift, bool native4k)
{
    unsigned offset = page*(4u<<native4k);
    unsigned mask = native4k ? 255u : 15u;
    unsigned value = native4k ? shift*17u : shift;
    x->scales = (x->scales & ~(mask<<offset)) | (value<<offset);
}

static bool replace_extras(PagedLoop *p, unsigned v, unsigned g, const PcmExtent *x)
{
    unsigned n = p->extra_count[v];
    for (unsigned i=0; i<n;) {
        PcmExtra *a = &p->extra[v][i];
        if (a->first!=g || a->count!=1) { ++i; continue; }
        *a = p->extra[v][--n];
    }
    for (unsigned i=0; i<n; ++i) {
        PcmExtra *a = &p->extra[v][i];
        unsigned d = extra_index(a,g);
        if (d>=a->count) continue;
        unsigned step = extra_step(a);
        bool overlay = (a->kind&7u)<4;
        if (!d) {
            a->first += step;
            if (overlay) ++a->value;
            --a->count;
        } else {
            if (d+1<a->count) {
                if (n==MAX_EXTRAS) return false;
                p->extra[v][n++] = (PcmExtra){g+step,a->kind,a->count-d-1,
                    a->value+(overlay ? d+1 : 0)};
            }
            a->count = d;
        }
    }
    p->extra_count[v] = n;
    for (unsigned k=0; k<(4u>>p->native4k); ++k) {
        uint32_t row = ditto_pcm_cow_page(&x->cow,k);
        if (!row) continue;
        unsigned scale = sample_shift(x->scales,k*(PAGE_WORDS<<p->native4k));
        if (!add_extra(p,v,g,k,row | ((scale^x->shift)<<18))) return false;
    }
    uint32_t first = x->fmt.seed0, second = x->fmt.seed1;
    if (x->fmt.mode==DITTO_PCM_DELTA2 && !x->fmt.bits) {
        // A straight line has the same intercept and slope in every group.
        second -= first;
        first -= second*g*GROUP_FRAMES;
    }
    return add_extra(p,v,g,4,first) && add_extra(p,v,g,5,second) &&
           add_extra(p,v,g,6,(uint32_t)x->bias) && add_extra(p,v,g,7,x->wide_sample);
}

static bool extent_at(PagedLoop *p, unsigned v, unsigned group, PcmExtent *x)
{
    if (v >= VERSIONS || group >= p->groups) return false;
    unsigned i = find_run(p,v,group);
    if (i == p->run_count[v]) return false;
    PcmRun *r = run_at(p,v,i);
    if (group < r->first) return false;
    uint32_t code = run_code(p,r,group-r->first);
    unsigned row = code&ROW_MASK;
    unsigned mode = (code>>18)&7u, bits = (code>>21)&63u;
    unsigned frames = p->length-group*GROUP_FRAMES;
    if (frames > GROUP_FRAMES) frames = GROUP_FRAMES;
    unsigned order = mode >= DITTO_PCM_DELTA0 && mode <= DITTO_PCM_DELTA2 ?
        mode-DITTO_PCM_DELTA0 : 0;
    if (order >= frames || mode > DITTO_PCM_SIGNED24 || bits > 32 ||
        (code>>27)>8 || (mode == DITTO_PCM_CONSTANT && bits) ||
        (mode == DITTO_PCM_RAW32 && bits!=32) ||
        (mode >= DITTO_PCM_ALIGNED24 && bits!=24)) return false;
    unsigned bytes = ((frames-order)*bits+7u)/8u, pages = (bytes+2047u)/2048u;
    unsigned physical = physical_pages(pages,p->native4k);
    if (physical && (row < NAND_BLOCK_PAGES || row/NAND_BLOCK_PAGES >= p->blocks ||
        row%NAND_BLOCK_PAGES+physical > NAND_BLOCK_PAGES ||
        !marked(p->permitted,row/NAND_BLOCK_PAGES))) return false;
    x->shift = code>>27;
    x->scales = x->shift*0x1111u;
    x->bias = 0;
    x->wide_sample = 0;
    x->fmt = (DittoPcmEncoding){0,0,frames,bytes,mode,bits,pages,DITTO_PCM_CODEC_VERSION};
    x->base = (DittoPcmLocator){row,physical,0,DITTO_PCM_EXTENT_FULL};
    if (!ditto_pcm_cow_init(&x->cow,&x->base)) return false;
    for (i=0; i<p->extra_count[v]; ++i) {
        PcmExtra *a = &p->extra[v][i];
        unsigned d = extra_index(a,group);
        if (d>=a->count) continue;
        unsigned kind = a->kind&7u;
        if (kind==4) x->fmt.seed0 = a->value;
        else if (kind==5) x->fmt.seed1 = a->value;
        else if (kind==6) x->bias = (int32_t)a->value;
        else if (kind==7) {
            if (x->wide_sample || a->value>>24 || (uint16_t)a->value-1u>=frames) return false;
            x->wide_sample=a->value;
        }
        else {
            unsigned scale = x->shift^(a->value>>18);
            unsigned overlay = (a->value&ROW_MASK)+d;
            if (scale>8u || kind>=raw_pages(frames,p->native4k) ||
                ditto_pcm_cow_page(&x->cow,kind) ||
                !ditto_pcm_cow_update(&x->cow,kind,overlay,p->blocks)) return false;
            overlay_scale(x,kind,scale,p->native4k);
        }
    }
    if (x->wide_sample && (x->bias || sample_shift(x->scales,(uint16_t)x->wide_sample-1u)))
        return false;
    if (mode==DITTO_PCM_DELTA2 && !bits) {
        x->fmt.seed0 += x->fmt.seed1*group*GROUP_FRAMES;
        x->fmt.seed1 += x->fmt.seed0;
    }
    return true;
}

static bool run_formats(const PcmRun *r, unsigned count, uint8_t *digits)
{
    if (mixed_run(r)) return unpack_formats(r,digits);
    if (r->code & RAW_SHIFT_RUN) {
        unsigned shifts=shift_digits(r);
        for (unsigned i=0; i<count; ++i) {
            unsigned s=shifts%9u;
            digits[i] = s<4 ? s : s+12u;
            shifts /= 9u;
        }
        return true;
    }
    for (unsigned i=0; i<FORMAT_COUNT; ++i) {
        if ((r->code&~ROW_MASK)!=mixed_formats[i]) continue;
        for (unsigned k=0; k<count; ++k) digits[k]=i;
        return true;
    }
    return false;
}

static bool merge_runs(PagedLoop *p, PcmRun *l, const PcmRun *r)
{
    unsigned n = run_length(l), m = run_length(r);
    if (l->first+n!=r->first) return false;
    if ((l->code>>27)<=8u &&
        ((l->code^r->code)&~ROW_MASK)==0 &&
        (l->code&ROW_MASK)+n*stride(p,l->code)==(r->code&ROW_MASK)) {
        l->count += m;
        return true;
    }
    if (n+m>8u) return false;
    unsigned row = l->code&ROW_MASK, right = r->code&ROW_MASK;
    if (!mixed_run(l) && !mixed_run(r) &&
        ((l->code&RAW_SHIFT_RUN) || ((l->code>>18)&511u)==256u) &&
        ((r->code&RAW_SHIFT_RUN) || ((r->code>>18)&511u)==256u)) {
        if (row+n*(4u>>p->native4k)!=right) return false;
        *l = shifted_run(l->first,n+m,row,shift_digits(l)+pow9[n]*shift_digits(r));
        return true;
    }
    if (row && right && (right<=row || right-row>32u)) return false;
    uint8_t digits[8];
    if (!run_formats(l,n,digits) || !run_formats(r,m,digits+n)) return false;
    if (n+m>6u)
        for (unsigned i=0; i<n+m; ++i) if (digits[i]>=8u) return false;
    if (row && right && aligned_row(p,mixed_row(p,row,digits,n),digits+n,m)!=right) return false;
    *l = packed_run(l->first,n+m,row ? row : right,digits);
    return true;
}

static bool compact_runs(PagedLoop *p, unsigned v)
{
    unsigned n = p->run_count[v], used = 0;
    for (unsigned i=0; i<n; ++i) {
        PcmRun r = *run_at(p,v,i);
        if (used && merge_runs(p,run_at(p,v,used-1),&r)) continue;
        *run_at(p,v,used++) = r;
    }
    p->run_count[v] = used;
    return used != n;
}

static bool compact_extras(PagedLoop *p, unsigned v)
{
    unsigned n = p->extra_count[v], original = n;
    for (unsigned i=0; i<n; ++i) {
        PcmExtra *a = &p->extra[v][i];
        for (unsigned j=i+1; j<n;) {
            PcmExtra *b = &p->extra[v][j];
            if (a->kind != b->kind || a->count+b->count > 255u) {
                ++j;
                continue;
            }
            PcmExtra *first = a->first < b->first ? a : b;
            PcmExtra *second = first == a ? b : a;
            if (first->first+first->count*extra_step(first) != second->first ||
                ((a->kind&7u) < 4u ?
                 (first->value/64u != second->value/64u ||
                  first->value+first->count != second->value) :
                 first->value != second->value)) {
                ++j;
                continue;
            }
            if (first == b) {
                a->first = b->first;
                a->value = b->value;
            }
            a->count += b->count;
            p->extra[v][j] = p->extra[v][--n];
            j = i+1;
        }
    }
    p->extra_count[v] = n;
    return n != original;
}

static bool extra_space(PagedLoop *p, unsigned v, unsigned group,
                        const PcmExtent *x, unsigned cow_pages)
{
    unsigned n = p->extra_count[v];
    if (n+16u<=MAX_EXTRAS) return true;
    uint32_t first = x->fmt.seed0, second = x->fmt.seed1;
    if (x->fmt.mode==DITTO_PCM_DELTA2 && !x->fmt.bits) {
        second -= first;
        first -= second*group*GROUP_FRAMES;
    }
    unsigned required = n+(unsigned)!!first+!!second+!!x->bias+!!x->wide_sample+cow_pages;
    for (unsigned i=0; i<n; ++i) {
        PcmExtra *a = &p->extra[v][i];
        unsigned d = extra_index(a,group);
        if (d>=a->count) continue;
        if (a->count==1) --required;
        else if (d && d+1u<a->count) ++required;
    }
    if (required<=MAX_EXTRAS) return true;
    if (!compact_extras(p,v)) return false;
    return extra_space(p,v,group,x,cow_pages);
}

static bool set_extent(PagedLoop *p, unsigned v, unsigned group, const PcmExtent *x,
                       bool publish)
{
    if (!extra_space(p,v,group,x,ditto_pcm_cow_pages(&x->cow))) return false;
    unsigned i = find_run(p,v,group), n = p->run_count[v];
    uint32_t code = x->base.first_row | ((uint32_t)x->fmt.mode<<18) |
                    ((uint32_t)x->fmt.bits<<21) | (x->shift<<27);
    PcmRun r = {group,1,code}, pieces[3];
    unsigned count = 0, end = i;
    if (i < n) {
        PcmRun old = *run_at(p,v,i);
        if (old.first > group) return false;
        if (run_code(p,&old,group-old.first)==code)
            return !publish || replace_extras(p,v,group,x);
        if (old.first < group) pieces[count++] = slice_run(p,&old,0,group-old.first);
        pieces[count++] = r;
        if (old.first+run_length(&old) > group+1)
            pieces[count++] = slice_run(p,&old,group+1-old.first,old.first+run_length(&old)-group-1);
        ++end;
    } else pieces[count++] = r;
    if (i) {
        PcmRun left = *run_at(p,v,i-1);
        if (merge_runs(p,&left,&pieces[0])) {
            pieces[0] = left;
            --i;
        }
    }
    if (count>1) {
        unsigned kept=1;
        for (unsigned k=1; k<count; ++k)
            if (!merge_runs(p,&pieces[kept-1],&pieces[k])) pieces[kept++]=pieces[k];
        count=kept;
    }
    if (end < n && merge_runs(p,&pieces[count-1],run_at(p,v,end))) ++end;
    unsigned total = i+count+(n-end);
    if (total > MAX_RUNS) {
        if (!compact_runs(p,v)) return false;
        return set_extent(p,v,group,x,publish);
    }
    if (!publish) return true;
    if (total > n) for (unsigned k=n; k>end; --k)
        *run_at(p,v,k-1+total-n) = *run_at(p,v,k-1);
    if (total < n) for (unsigned k=end; k<n; ++k)
        *run_at(p,v,k+total-n) = *run_at(p,v,k);
    for (unsigned k=0; k<count; ++k) *run_at(p,v,i+k) = pieces[k];
    p->run_count[v] = total;
    return replace_extras(p,v,group,x);
}

static void mark_map(PagedLoop *p, unsigned v, uint32_t *mask)
{
    for (unsigned k=0; k<p->run_count[v]; ++k) {
        PcmRun *r = run_at(p,v,k);
        unsigned row = r->code & ROW_MASK;
        if (mixed_run(r)) {
            if (!row || row/64u>=p->blocks) continue;
            mark(mask,row/64u);
            unsigned length = run_length(r);
            uint8_t digits[8];
            if (row%64u+length*(4u>>p->native4k)>64u && unpack_formats(r,digits) &&
                mixed_row(p,row,digits,length)>(row/64u+1u)*64u &&
                row/64u+1u<p->blocks) mark(mask,row/64u+1u);
            continue;
        }
        unsigned pages = (r->code & RAW_SHIFT_RUN) ? (4u >> p->native4k) :
                         stride(p,r->code);
        if (!row || !pages) continue;
        unsigned length = run_length(r);
        unsigned last_row = row+pages*(length-1u);
        unsigned tail_pages = pages;
        if (r->first+length==p->groups) {
            PcmExtent tail;
            if (extent_at(p,v,p->groups-1u,&tail)) tail_pages = tail.base.pages;
        }
        unsigned last = (last_row+tail_pages-1u)/64u;
        for (unsigned b=row/64u; b<=last && b<p->blocks; ++b) mark(mask,b);
    }
    for (unsigned k=0; k<p->extra_count[v]; ++k) {
        PcmExtra *a = &p->extra[v][k];
        unsigned row = a->value&ROW_MASK;
        if ((a->kind&7u)<4 && row<p->blocks*64u) mark(mask,row/64u);
    }
}

static void protect_pair(PagedLoop *p, const MediaJob *pair)
{
    for (unsigned i=0; i<BLOCK_WORDS; ++i) p->protected[i] = 0;
    if (!pair->value) return;
    mark_map(p,pair->a,p->protected);
    if (pair->value>>24) mark_map(p,pair->b,p->protected);
}

static bool valid_voice(PagedLoop *p, unsigned v)
{
    unsigned next = 0;
    for (unsigned i=0; i<p->run_count[v]; ++i) {
        PcmRun *r = run_at(p,v,i);
        unsigned length = run_length(r);
        if (r->first != next || !length || next+length > p->groups ||
            ((r->code&RAW_SHIFT_RUN) && shift_digits(r)>=pow9[length])) return false;
        next += length;
        PcmExtent x;
        unsigned row = r->code&ROW_MASK;
        if (mixed_run(r)) {
            uint8_t digits[8];
            if (length<2 || !unpack_formats(r,digits) ||
                mixed_row(p,row,digits,length)>p->blocks*64u) return false;
            bool used = false;
            for (unsigned g=r->first; g<next; ++g) {
                if (!extent_at(p,v,g,&x)) return false;
                if (!x.base.pages) continue;
                if (!used && row!=x.base.first_row) return false;
                used = true;
            }
            if (used!=!!row) return false;
            continue;
        }
        unsigned pages = (r->code&RAW_SHIFT_RUN) ? (4u>>p->native4k) :
                         stride(p,r->code);
        if (!extent_at(p,v,r->first,&x) || !extent_at(p,v,next-1,&x) ||
            row+pages*(length-1u)!=x.base.first_row) return false;
        if (pages) {
            unsigned last_row = row+pages*(length-1u);
            unsigned last = (last_row+x.base.pages-1u)/NAND_BLOCK_PAGES;
            if (last>=p->blocks) return false;
            for (unsigned boundary=(row/NAND_BLOCK_PAGES+1u)*NAND_BLOCK_PAGES;
                 boundary<=last_row; boundary+=NAND_BLOCK_PAGES)
                if ((boundary-row)%pages) return false;
            for (unsigned b=row/NAND_BLOCK_PAGES; b<=last; ++b)
                if (!marked(p->permitted,b)) return false;
        }
    }
    if (next != p->groups) return false;
    for (unsigned i=0; i<p->extra_count[v]; ++i) {
        PcmExtent x;
        PcmExtra *a = &p->extra[v][i];
        unsigned kind = a->kind&7u, step = extra_step(a);
        unsigned last = a->first+(a->count-1u)*step;
        if (!a->count || last>=p->groups ||
            (kind<4 && ((a->value&ROW_MASK)>=p->blocks*64u || a->value%64u+a->count>64u)) ||
            !extent_at(p,v,a->first,&x)) return false;
        if (kind<4 || kind==7)
            for (unsigned g=a->first+step; g<last; g+=step)
                if (!extent_at(p,v,g,&x)) return false;
        if (!extent_at(p,v,last,&x)) return false;
        DittoPcmCowMap cow;
        if (!ditto_pcm_cow_init(&cow,&x.base)) return false;
        for (unsigned k=0; k<4; ++k) {
            unsigned row = ditto_pcm_cow_page(&x.cow,k);
            if (row && (k >= raw_pages(x.fmt.frames,p->native4k) || !marked(p->permitted,row/64u) ||
                !ditto_pcm_cow_update(&cow,k,row,p->blocks))) return false;
        }
    }
    return true;
}

// The same eight-byte runs are consumed on boot and used by the live reader.
static unsigned map_size(PagedLoop *p, unsigned v)
{
    return 8u*(p->run_count[v]+p->extra_count[v]);
}

static unsigned owned_bytes(PagedLoop *p)
{
    return ((p->blocks+63u)/64u)*8u;
}

static bool transfer_voice(PagedLoop *p, unsigned v, unsigned offset, uint8_t data[8], bool load)
{
    unsigned bytes = 8u*p->run_count[v];
    if (offset < bytes) {
        PcmRun *r = run_at(p,v,offset/8u);
        if (load) {
            r->first = df_get32(data);
            r->count = df_get32(data)>>16;
            r->code = df_get32(data+4);
        } else {
            df_put32(data,r->first | ((uint32_t)r->count<<16));
            df_put32(data+4,r->code);
        }
        return true;
    }
    offset -= bytes;
    if (offset/8u >= p->extra_count[v]) return false;
    PcmExtra *a = &p->extra[v][offset/8u];
    if (load) {
        a->first = (uint16_t)(data[0] | (data[1]<<8));
        a->kind = data[2];
        a->count = data[3];
        a->value = df_get32(data+4);
    } else {
        df_put32(data,a->first | ((uint32_t)a->kind<<16) | ((uint32_t)a->count<<24));
        df_put32(data+4,a->value);
    }
    return true;
}

static bool save_stable(void *ctx)
{
    Journal *j = ctx;
    return j->saving && j->phase == JOURNAL_ONLINE && !j->p->readonly;
}

static bool transfer_map(Journal *j, unsigned offset, uint8_t data[8], bool load)
{
    PagedLoop *p = j->p;
    unsigned a = j->pair.a, b = j->pair.b;
    if (offset < 32u) {
        if (load) j->header[offset/4] = df_get32(data), j->header[offset/4+1] = df_get32(data+4);
        else df_put32(data,j->header[offset/4]), df_put32(data+4,j->header[offset/4+1]);
        return true;
    }
    offset -= 32u;
    for (unsigned i=0; i<2; ++i) {
        unsigned bytes = !i ? j->header[7]&32767u : (j->header[7]&MAP_OWNED ? owned_bytes(p) : 0);
        if (offset<bytes) {
            uint32_t *words = (i ? p->owned : j->retired)+offset/4;
            if (load) words[0] = df_get32(data), words[1] = df_get32(data+4);
            else df_put32(data,words[0]), df_put32(data+4,words[1]);
            return true;
        }
        offset -= bytes;
    }
    if (j->header[6]==MAP_OVERLAYS) offset += 8u*p->run_count[a];
    if (offset < map_size(p,a)) return transfer_voice(p,a,offset,data,load);
    return transfer_voice(p,b,offset-map_size(p,a),data,load);
}

static bool map_source(void *ctx, uint32_t offset, uint8_t *data, unsigned count)
{
    Journal *j = ctx;
    if (count != 8 || offset >= j->length) return false;
    if (j->mode_write) {
        df_put32(data,MODE_MAGIC);
        df_put32(data+4,atomic_load_explicit(&j->p->single_tap,memory_order_relaxed));
        return true;
    }
    if (j->switching) {
        df_put32(data,SWAP_MAGIC);
        df_put32(data+4,j->pair.value);
        return true;
    }
    return transfer_map(j,offset,data,false);
}

static bool map_consume(void *ctx, uint32_t kind, uint32_t sequence, uint32_t offset,
                        const uint8_t *src, unsigned count, bool begin)
{
    Journal *j = ctx;
    PagedLoop *p = j->p;
    (void)sequence;
    if (kind != DF_SNAPSHOT && kind != DF_DELTA) return false;
    if (begin) {
        j->length = count;
        return (count == 8 && kind == DF_DELTA) || (count >= 32 && !(count&7u));
    }
    if (count != 8 || offset+8 > j->length) return false;
    if (j->length == 8) {
        if (df_get32(src) == MODE_MAGIC) {
            if (df_get32(src+4)>1u) return false;
            atomic_store_explicit(&p->single_tap,df_get32(src+4),memory_order_relaxed);
            return true;
        }
        if (df_get32(src) != SWAP_MAGIC || !(j->pair.value>>24) ||
            df_get32(src+4) != (j->pair.value ^ (3u<<24))) return false;
        unsigned t = j->pair.a;
        j->pair.a = j->pair.b;
        j->pair.b = t;
        j->pair.value = df_get32(src+4);
        t = j->pair.peak;
        j->pair.peak = j->pair.alternate_peak;
        j->pair.alternate_peak = t;
        return true;
    }
    uint8_t data[8];
    for (unsigned k=0; k<8; ++k) data[k] = src[k];
    if (!transfer_map(j,offset,data,true)) return false;
    if (offset == 24) {
        uint32_t *h = j->header;
        if (h[0] != MAP_MAGIC || h[1] != j->signature || (h[2]>>24)>2u ||
            (h[2]&0xffffffu)>MAX_FRAMES || (h[2] && !(h[2]&0xffffffu)) ||
            (h[7]&32767u)>sizeof j->retired || (h[7]&7u) ||
            ((h[7]>>16)&4095u)>=p->blocks || (h[7]&0xe0000000u) ||
            ((h[7]&MAP_OWNED) && kind!=DF_SNAPSHOT)) return false;
        bool inherit = h[6]==MAP_INHERIT || h[6]==MAP_OVERLAYS;
        unsigned a = inherit ? j->pair.b : 0, b = inherit ? j->pair.a : 1;
        if (inherit && (kind!=DF_DELTA || (h[2]>>24)!=1 || !p->length ||
            p->length!=(h[2]&0xffffffu) || a==b || !p->run_count[b])) return false;
        atomic_store_explicit(&p->single_tap,(h[7]&MAP_MODE_SINGLE)!=0,memory_order_relaxed);
        p->length = h[2]&0xffffffu;
        p->groups = group_count(p->length);
        j->pair = (MediaJob){SAVE_PAIR,a,b,h[2],h[3],h[4],0};
        for (unsigned v=0; v<(inherit ? 1u : 2u); ++v) {
            unsigned n = h[5+v]&65535u, m = h[5+v]>>16;
            if (n>MAX_RUNS || n>p->groups || m>MAX_EXTRAS || m>8u*p->groups ||
                ((v==0 ? !!p->length : !!(h[2]>>24)) != !!n)) return false;
            p->run_count[v ? b : a] = n;
            p->extra_count[v ? b : a] = m;
        }
        unsigned bytes = 32u+(h[7]&32767u)+map_size(p,a);
        if (h[7]&MAP_OWNED) bytes += owned_bytes(p);
        if (!inherit) bytes += map_size(p,b);
        if (h[6]==MAP_OVERLAYS) {
            if (p->run_count[a]!=p->run_count[b]) return false;
            for (unsigned i=0; i<p->run_count[b]; ++i) *run_at(p,a,i) = *run_at(p,b,i);
            bytes -= 8u*p->run_count[a];
        }
        if (j->length!=bytes) return false;
        for (unsigned i=0; i<BLOCK_WORDS; ++i) j->retired[i] = 0;
    }
    // Every committed extent is durable evidence of ownership, also after CLEAR.
    if (offset+8u==j->length && p->length) {
        mark_map(p,j->pair.a,p->owned);
        if (j->pair.value>>24) mark_map(p,j->pair.b,p->owned);
    }
    return true;
}

static bool start_save(Journal *j, MediaJob job)
{
    PagedLoop *p = j->p;
    unsigned a = job.a, b = job.b;
    j->pair = job;
    j->saving = true;
    j->mode_write = false;
    int bank = df_journal_current(&j->log);
    uint32_t room = bank < 0 || j->log.banks[bank].damaged ? 0 :
        (bank+1u)*DF_BANK_BYTES-j->log.banks[bank].next;
    j->switching = room >= 32 && !j->retired_dirty &&
        p->block_cursor == j->saved_cursor && (job.value>>24) &&
        j->saved.a == b && j->saved.b == a &&
        j->map_epoch[a] == j->saved_epoch[1] &&
        j->map_epoch[b] == j->saved_epoch[0] &&
        job.peak == j->saved.alternate_peak &&
        job.alternate_peak == j->saved.peak &&
        (job.value ^ j->saved.value) == (3u<<24);
    if (j->switching) {
        j->length = 8u;
        return df_journal_begin(&j->log,DF_DELTA,8u,map_source,save_stable,j);
    }
    unsigned retired = BLOCK_WORDS;
    while (retired && !(j->retired[retired-1] | j->retired[retired-2])) retired -= 2;
    uint32_t *h = j->header;
    h[0] = MAP_MAGIC;
    h[1] = j->signature;
    h[2] = job.value;
    h[3] = job.peak;
    h[4] = job.alternate_peak;
    h[5] = p->run_count[a] | ((uint32_t)p->extra_count[a]<<16);
    h[6] = job.value>>24 ? p->run_count[b] | ((uint32_t)p->extra_count[b]<<16) : 0;
    h[7] = retired*4u | (p->block_cursor<<16) |
        (atomic_load_explicit(&p->single_tap,memory_order_relaxed) ? MAP_MODE_SINGLE : 0u);
    j->length = 32u+retired*4u+map_size(p,a)+(h[6] ? map_size(p,b) : 0);
    if ((job.value>>24)==1 && j->saved.a==b &&
        j->map_epoch[b]==j->saved_epoch[0] &&
        (j->saved.value&0xffffffu)==(job.value&0xffffffu)) {
        bool same = p->run_count[a]==p->run_count[b];
        for (unsigned i=0; same && i<p->run_count[a]; ++i) {
            PcmRun *x = run_at(p,a,i), *y = run_at(p,b,i);
            same = x->first==y->first && x->count==y->count && x->code==y->code;
        }
        unsigned delta = 32u+retired*4u+map_size(p,a)-(same ? 8u*p->run_count[a] : 0);
        if (room>=delta+24u) {
            h[6] = same ? MAP_OVERLAYS : MAP_INHERIT;
            j->length = delta;
        }
    }
    bool rollover = room < j->length+24u;
    if (rollover && bank>=0) {
        h[7] |= MAP_OWNED;
        j->length += owned_bytes(p);
    }
    return df_journal_begin(&j->log,rollover ? DF_SNAPSHOT : DF_DELTA,
                            j->length,map_source,save_stable,j);
}

static bool media_start(void *ctx, uint32_t row, int32_t *data, bool write)
{
    Journal *j = ctx;
    PagedLoop *p = j->p;
    j->since = j->now;
    j->last_status = 0;
    j->read_row = row;
    j->retried_read = false;
    return row/64u < p->blocks && marked(p->permitted,row/64u) &&
           (!write || (!p->readonly && !marked(p->quarantined,row/64u))) &&
           p->port.start(p->port.context,row,data,write);
}

static int media_poll(void *ctx)
{
    Journal *j = ctx;
    PagedLoop *p = j->p;
    int status = p->port.poll(p->port.context);
    if (!status && j->now-j->since >= p->port.timeout) status = -1;
    if (j->io==IO_READ && (status==1 || status==PAGE_ECC_FAILURE) &&
        p->read[p->produced%READ_RING].epoch !=
            atomic_load_explicit(&p->requested,memory_order_relaxed))
        status = PAGE_OBSOLETE_READ;
    if (status==PAGE_ECC_FAILURE && !j->media.writing && !j->retried_read) {
        j->retried_read = true;
        j->since = j->now;
        if (!p->port.start(p->port.context,j->read_row,j->media.read_target,false)) return -1;
        ++j->read_retries;
        return 0;
    }
    if (status == PAGE_VERIFY_STARTED) j->since = j->now;
    j->last_status = status;
    return status;
}

static bool media_reserve(void *ctx, uint32_t row)
{
    Journal *j = ctx;
    PagedLoop *p = j->p;
    return !p->readonly && row/64u == j->alloc.block &&
        !marked(p->quarantined,j->alloc.block) &&
        p->reserve_row && p->reserve_row(row);
}

static bool media_stable(void *ctx, uint32_t revision)
{
    Journal *j = ctx;
    return j->revision == revision && !j->p->readonly;
}

static bool journal_init(Journal *j, PagedLoop *p, uint32_t signature)
{
    *j = (Journal){.p=p,.phase=JOURNAL_SCAN,.signature=signature};
    DittoPcmMediaPort port = {j,media_start,media_poll,media_reserve,media_stable};
    if (!ditto_pcm_media_init(&j->media,port,p->dma)) return false;
    j->media.native4k = p->native4k;
    return true;
}

static bool journal_mount(Journal *j, Looper *e)
{
    PagedLoop *p = j->p;
    p->readonly = !j->flash.qualified;
    if (!df_journal_open(&j->log,&j->flash)) return false;
    if (df_journal_current(&j->log)<0) {
        if (p->readonly || j->log.banks[1].damaged) return false;
        if (j->log.banks[0].damaged) {
            // A torn first transaction can only be superseded in an untouched bank.
            uint8_t h[24];
            if (!df_read(0,h,sizeof h) || df_get32(h)!=DF_RECORD_MAGIC ||
                df_get32(h+4)!=1 || (!df_blank(8,8) && (!df_header_valid(h) ||
                df_get32(h+8)!=DF_SNAPSHOT || df_get32(h+12)>DF_BANK_BYTES-24u)) ||
                (!df_blank(16,8) && (df_get32(h+16)!=MAP_MAGIC ||
                 df_get32(h+20)!=j->signature))) return false;
            unsigned end = df_blank(8,8) ? 8u : 24u+df_get32(h+12);
            if ((end&7u) || end > 24u+32u+sizeof j->retired+8u*(MAX_RUNS+MAX_EXTRAS) ||
                !df_blank(end,DF_BANK_BYTES-end)) return false;
            j->log.commission_sector = DF_BANK_BYTES/DF_SECTOR;
        }
        return true;
    }
    if (!df_journal_replay(&j->log,map_consume,j)) return false;
    MediaJob pair = j->saved = j->pair;
    if (!valid_voice(p,pair.a) || ((pair.value>>24) && !valid_voice(p,pair.b)))
        return false;
    for (unsigned i=0; i<BLOCK_WORDS; ++i) p->quarantined[i] |= j->retired[i];
    protect_pair(p,&pair);
    p->current = pair.a;
    p->alternate = pair.b;
    p->peak[pair.a] = pair.peak;
    p->peak[pair.b] = pair.alternate_peak;
    p->block_cursor = (j->header[7]>>16)&4095u;
    if (p->block_cursor>=p->blocks) return false;
    j->saved_cursor = p->block_cursor;
    e->transport = (Transport){.mode=p->length ? LOOP_STOP : LOOP_EMPTY,
        .length=p->length,.limit=e->transport.limit,
        .can_undo=(pair.value>>24)==1,.can_redo=(pair.value>>24)==2};
    prefer_current(p);
    if (p->length > CACHE_FRAMES) p->warmup = READ_AHEAD;
    if (p->length) p->requested = p->epoch = 1;
    return true;
}

static void finish_job(PagedLoop *p)
{
    atomic_fetch_add_explicit(&p->done,1,memory_order_release);
}

static void reset_reader(PagedLoop *p, unsigned group)
{
    if (p->voice && !p->read[p->produced%READ_RING].short_tail)
        p->next_bank ^= 1u;
    p->voice = 0;
    p->next_group = group;
    atomic_store(&p->consumed,atomic_load(&p->produced));
}

static bool retire_block(Journal *j, unsigned b)
{
    PagedLoop *p = j->p;
    if (!b || b >= p->blocks || !p->quarantine || !p->quarantine(b)) return false;
    mark(p->quarantined,b);
    mark(j->retired,b);
    j->retired_dirty = true;
    return true;
}

static int allocate_rows(Journal *j, unsigned pages)
{
    if (!pages) return 1;
    PagedLoop *p = j->p;
    if (j->alloc.block && !j->alloc.closed && j->alloc.next_page+pages<=64u) return 1;
    ditto_pcm_row_abandon(&j->alloc);
    if (!p->claim || p->readonly) return -1;
    if (!p->scanned && !j->claiming) {
        for (unsigned i=0; i<BLOCK_WORDS; ++i) p->live[i] = p->protected[i];
        for (unsigned v=0; v<VERSIONS; ++v) mark_map(p,v,p->live);
    }
    for (unsigned n=0; n<16; ++n) {
        if (p->scanned >= p->blocks) return -1;
        unsigned b = p->block_cursor;
        p->block_cursor = (b+1u)%p->blocks;
        ++p->scanned;
        if (!marked(p->permitted,b) || marked(p->live,b) || marked(p->quarantined,b))
            continue;
        j->claiming = false;
        ProbeStatus status = p->claim(b);
        if (status==PROBE_ERROR) return -1;
        if (status==PROBE_BAD) {
            mark(p->quarantined,b);
            continue;
        }
        if (status==PROBE_ERASED) {
            mark(p->owned,b);
            p->scanned = 0;
            return ditto_pcm_row_bind(&j->alloc,b,p->blocks,true) ? 1 : -1;
        }
        if (status==PROBE_BUSY) {
            j->claiming = true;
            p->block_cursor = b;
            --p->scanned;
            return 0;
        }
        if (!marked(p->owned,b)) {
            mark(p->quarantined,b);
            continue;
        }
        if (p->recycler && !marked(p->quarantined,b) && p->recycler->start(b)) {
            j->since = j->now;
            j->io = IO_RECYCLE;
            j->recycling = b;
            return 0;
        }
    }
    return 0;
}

static bool pcm_center(int64_t lo, int64_t hi, unsigned bits, unsigned shift, int32_t *bias)
{
    int64_t range = INT64_C(1)<<(bits+shift-1);
    int64_t lower = (hi-range+(1u<<shift)+255)>>8;
    int64_t upper = (lo+range)>>8;
    if (lower<INT32_MIN) lower=INT32_MIN;
    if (upper>INT32_MAX) upper=INT32_MAX;
    if (lower>upper) return false;
    if (*bias<lower || *bias>upper) {
        uint32_t differing = (uint32_t)lower^(uint32_t)upper;
        unsigned width = differing ? 31u-__builtin_clz(differing) : 0;
        *bias = (int32_t)((uint32_t)upper & (UINT32_MAX<<width));
    }
    return true;
}

static unsigned shift_pcm(int32_t *dst, const int32_t *low, const int8_t *high,
                          unsigned frames, int32_t *bias, bool full, uint32_t *wide_sample)
{
    int64_t lo = INT64_MAX, hi = INT64_MIN;
    uint32_t bits = 0;
    for (unsigned i=0; i<frames; ++i) {
        int64_t x = wide_pcm(low[i],high[i]);
        if (x<lo) lo=x;
        if (x>hi) hi=x;
        bits |= (uint32_t)low[i];
    }
    uint32_t peak = sample_peak(hi);
    if (sample_peak(lo)>peak) peak = sample_peak(lo);
    unsigned shift = peak > 0x800000u ? 9u-__builtin_clz(peak-1u) : 0;
    int64_t center = 0;
    if (bias) {
        int32_t hint = *bias;
        bool narrow = full && hi-lo<0x1000000 && (lo<-0x800000 || hi>=0x800000);
        if (narrow && pcm_center(lo,hi,24,0,&hint)) {
            shift = 0;
        } else if ((!full && hint) || (bits & ((1u<<shift)-1u))) {
            unsigned s = 0;
            while (s<shift && !pcm_center(lo,hi,32,s,&hint)) ++s;
            if (s==shift && (full || !pcm_center(lo,hi,32,s,&hint))) hint=0;
            shift=s;
        } else hint=0;
        *bias = hint;
        center = (int64_t)hint*256;
    }
    if (wide_sample && (bits&((1u<<shift)-1u))) {
        unsigned i=0;
        while (i<frames && high[i]==(low[i]>>31)) ++i;
        unsigned pos=i;
        if (pos<frames) {
            while (++i<frames && high[i]==(low[i]>>31)) {}
            if (i==frames) {
                *wide_sample = (uint32_t)(uint8_t)high[pos]<<16 | (pos+1u);
                if (bias) *bias=0;
                center=shift=0;
            }
        }
    }
    if (!shift) {
        if (center) {
            for (unsigned i=0; i<frames; ++i)
                dst[i] = (int32_t)((uint32_t)low[i]-(uint32_t)center);
        } else if (dst != low) __builtin_memcpy(dst,low,frames*sizeof(*dst));
        return 0;
    }
    unsigned half = 1u << (shift-1);
    int64_t limit = (INT64_C(0x7fffffffff)-center)>>shift;
    if (limit>INT32_MAX) limit = INT32_MAX;
    for (unsigned i=0; i<frames; ++i) {
        int64_t x = wide_pcm(low[i],high[i])-center;
        int64_t rounded = (x + (half-1u) + ((x>>shift)&1)) >> shift;
        dst[i] = (int32_t)(rounded>limit ? limit : rounded);
    }
    return shift;
}

static bool prepare_write(Journal *j, const MediaJob *job)
{
    PagedLoop *p = j->p;
    unsigned v = job->a, g = job->b, frames = job->value;
    bool cache = job->kind == WRITE_CACHE;
    unsigned mask = job->mask;
    if (cache && p->length && job->peak<VERSIONS &&
        job->peak!=v &&
        atomic_load_explicit(&p->tags[job->peak],memory_order_acquire)==job->alternate_peak) {
        CachedPcm *current = &p->cache[v], *previous = &p->cache[job->peak];
        for (unsigned page=0; page<GROUP_PAGES; ++page) {
            if (!(mask & (1u<<page)) || page*PAGE_WORDS>=frames) continue;
            unsigned start = g*GROUP_FRAMES+page*PAGE_WORDS;
            unsigned count = frames-page*PAGE_WORDS;
            if (count>PAGE_WORDS) count = PAGE_WORDS;
            unsigned i=0;
            while (i<count && current->low[start+i]==previous->low[start+i] &&
                   current->high[start+i]==previous->high[start+i]) ++i;
            if (i==count) mask &= ~(1u<<page);
        }
        if (atomic_load_explicit(&p->tags[job->peak],memory_order_acquire)!=job->alternate_peak)
            mask = job->mask;
    }
    j->effective_mask = (uint8_t)mask;
    if (p->length && !mask) { j->planned = true; return true; }
    j->slot = cache ? 0 : p->drained%WRITE_BUFFERS;
    int32_t *src = job->kind==WRITE_TAIL ? p->tail_low : p->buffer[j->slot];
    j->shift = 0;
    j->bias = 0;
    j->wide_sample = 0;
    bool room = p->extra_count[v]+16u<=MAX_EXTRAS;
    PcmExtent *x = &j->extent;
    if (p->length && (!extent_at(p,v,g,x) || x->fmt.frames!=frames)) return false;
    bool full = mask==(1u<<raw_pages(frames,false))-1u;
    if (p->length && room) {
        if (!full) j->bias=x->bias;
        else if (!cache && !(job->peak&255u))
            j->bias=(int32_t)((uint32_t)x->bias+(uint32_t)((int32_t)job->peak>>8));
    }
    int32_t *bias = room && (j->bias || full) ? &j->bias : NULL;
    uint32_t *wide = room && (full || !j->bias) ? &j->wide_sample : NULL;
    if (cache) {
        CachedPcm *c = &p->cache[v];
        j->shift = shift_pcm(src,c->low+g*GROUP_FRAMES,c->high+g*GROUP_FRAMES,frames,bias,full,wide);
    } else if (p->length) j->shift = shift_pcm(src,src,
        job->kind==WRITE_TAIL ? p->tail_high : p->high[j->slot],frames,bias,full,wide);
    DittoPcmUpdatePlan *plan = &j->plan;
    if (!ditto_pcm_plan(src,frames,&plan->full)) return false;
    DittoPcmEncoding *f = &plan->full;
    if (frames==GROUP_FRAMES && f->pages && f->mode>=DITTO_PCM_DELTA0 &&
        f->mode<=DITTO_PCM_DELTA2) {
        unsigned width = f->pages*8u-(f->mode!=DITTO_PCM_DELTA0);
        if (width>f->bits) {
            f->bits = width;
            f->bytes = ((frames-(f->mode-DITTO_PCM_DELTA0))*width+7u)/8u;
        }
    }
    unsigned reserve = p->length ? 0 : (GROUP_COUNT-g+5u)/6u;
    bool dense = p->run_count[v]+reserve >= MAX_RUNS-48u;
    if (dense || (!room && !inline_seed_bytes(f) && (f->seed0 || f->seed1)) ||
        (p->native4k && physical_pages(f->pages,true)==raw_pages(frames,true))) {
        *f = (DittoPcmEncoding){0,0,frames,frames*4u,DITTO_PCM_RAW32,32,
                                 (frames+511u)/512u,DITTO_PCM_CODEC_VERSION};
    }
    plan->strategy = DITTO_PCM_FULL;
    plan->program_pages = physical_pages(f->pages,p->native4k);
    if (p->length) {
        unsigned mask = j->effective_mask;
        if (p->native4k) mask = (unsigned)!!(mask&3u) | ((unsigned)!!(mask&12u)<<1);
        unsigned all = mask;
        unsigned dirty = __builtin_popcount(mask);
        for (unsigned k=0; k<4; ++k)
            if (ditto_pcm_cow_page(&x->cow,k)) all |= 1u<<k;
        if (j->bias==x->bias && dirty && dirty<plan->program_pages &&
            (x->fmt.mode == DITTO_PCM_RAW32 ||
             x->base.pages+(unsigned)__builtin_popcount(all) <= raw_pages(frames,p->native4k)) &&
            (room || extra_space(p,v,g,x,__builtin_popcount(all)))) {
            if (x->wide_sample) {
                unsigned pos = (uint16_t)x->wide_sample-1u;
                if (mask & (1u<<(pos/(PAGE_WORDS<<p->native4k)))) x->wide_sample=0;
            }
            if (j->wide_sample) {
                unsigned pos = (uint16_t)j->wide_sample-1u;
                if (mask & (1u<<(pos/(PAGE_WORDS<<p->native4k)))) x->wide_sample=j->wide_sample;
            }
            plan->strategy = DITTO_PCM_SPARSE;
            plan->program_pages = dirty;
            plan->dirty_mask = mask;
            for (unsigned k=0; k<(4u>>p->native4k); ++k)
                if (mask & (1u<<k)) overlay_scale(x,k,j->shift,p->native4k);
        }
    }
    j->planned = true;
    return true;
}

static void written(Journal *j, const MediaJob *job)
{
    PagedLoop *p = j->p;
    if (job->kind == WRITE_CACHE) atomic_fetch_sub(&p->cache_writes[job->a],1);
    else if (job->kind==WRITE_TAIL) p->tail_busy = false;
    else atomic_fetch_add_explicit(&p->drained,1,memory_order_release);
    j->planned = false;
    j->attempts = 0;
    finish_job(p);
}

static bool write_group(Journal *j, const MediaJob *job)
{
    PagedLoop *p = j->p;
    unsigned g = job->b, frames = job->value;
    if (job->a>=VERSIONS || g>=GROUP_COUNT || !frames || frames>GROUP_FRAMES ||
        (job->kind==WRITE_CACHE && (g>=CACHE_GROUPS || p->length>CACHE_FRAMES)) ||
        (job->kind==WRITE_TAIL && frames>PAGE_WORDS)) return false;
    if (p->length) {
        if (g>=p->groups) return false;
        unsigned remaining = p->length-g*GROUP_FRAMES;
        if (frames!=(remaining<GROUP_FRAMES ? remaining : GROUP_FRAMES) ||
            (job->mask & ~((1u<<((frames+PAGE_WORDS-1u)/PAGE_WORDS))-1u)))
            return false;
    }
    if (p->length && !job->mask) {
        written(j,job);
        return true;
    }
    if (!j->planned && !prepare_write(j,job)) return false;
    if (p->length && !j->effective_mask) {
        written(j,job);
        return true;
    }
    if (j->plan.strategy == DITTO_PCM_SPARSE &&
        p->extra_count[job->a]+16u>MAX_EXTRAS) {
        unsigned pages = 0;
        for (unsigned k=0; k<4; ++k)
            pages += ditto_pcm_cow_page(&j->extent.cow,k)!=0 ||
                     (j->plan.dirty_mask & (1u<<k))!=0;
        if (!extra_space(p,job->a,job->b,&j->extent,pages)) return false;
    }
    if (j->plan.strategy == DITTO_PCM_FULL && j->plan.program_pages &&
        j->alloc.block && !j->alloc.closed &&
        j->alloc.next_page+j->plan.program_pages<=64u &&
        (p->run_count[job->a]>=MAX_RUNS-2u ||
         p->extra_count[job->a]+16u>MAX_EXTRAS)) {
        PcmExtent next = {.fmt=j->plan.full,.shift=j->shift,.bias=j->bias,.wide_sample=j->wide_sample,
            .base={j->alloc.block*64u+j->alloc.next_page,j->plan.program_pages,0,0}};
        if (inline_seed_bytes(&next.fmt)) next.fmt.seed0 = next.fmt.seed1 = 0;
        if (!set_extent(p,job->a,job->b,&next,false)) return false;
    }
    if (j->plan.strategy == DITTO_PCM_FULL && j->plan.program_pages &&
        (!j->alloc.block || j->alloc.closed ||
         j->alloc.next_page+j->plan.program_pages>64u)) {
        for (unsigned attempt=0;; ++attempt) {
            unsigned n = p->run_count[job->a];
            unsigned i = find_run(p,job->a,job->b);
            unsigned extra = 1u;
            if (i < n && run_at(p,job->a,i)->first <= job->b) {
                PcmRun *r = run_at(p,job->a,i);
                extra = (r->first < job->b) +
                    (r->first + run_length(r) > job->b + 1u);
            }
            if (n + extra <= MAX_RUNS) break;
            if (attempt || !compact_runs(p,job->a)) return false;
        }
        if (p->extra_count[job->a]+16u>MAX_EXTRAS) {
            PcmExtent next = {.fmt=j->plan.full,.shift=j->shift,.bias=j->bias,.wide_sample=j->wide_sample};
            if (inline_seed_bytes(&next.fmt)) next.fmt.seed0 = next.fmt.seed1 = 0;
            if (!extra_space(p,job->a,job->b,&next,0)) return false;
        }
    }
    int ready = allocate_rows(j,j->plan.program_pages);
    if (ready<=0) return ready==0;
    PcmExtent *x = &j->extent;
    int32_t *src = job->kind==WRITE_TAIL ? p->tail_low : p->buffer[j->slot];
    if (j->plan.strategy == DITTO_PCM_SPARSE) {
        PcmExtent next = *x;
        uint32_t row = j->alloc.block*64u+j->alloc.next_page;
        for (unsigned k=0; k<4; ++k)
            if ((j->plan.dirty_mask & (1u<<k)) &&
                !ditto_pcm_cow_update(&next.cow,k,row++,p->blocks)) return false;
        if (!set_extent(p,job->a,job->b,&next,false)) return false;
        j->io = IO_WRITE;
        return ditto_pcm_media_write_overlay(&j->media,&j->alloc,&x->base,&x->fmt,
                          &x->cow,&j->plan,src,p->blocks,j->revision);
    }
    uint32_t first = j->plan.program_pages ? j->alloc.block*64u+j->alloc.next_page : 0;
    PcmExtent next = {.fmt=j->plan.full,.shift=j->shift,.bias=j->bias,.wide_sample=j->wide_sample,
                      .base={first,j->plan.program_pages,0,0}};
    if (inline_seed_bytes(&next.fmt)) next.fmt.seed0 = next.fmt.seed1 = 0;
    if (!set_extent(p,job->a,job->b,&next,false)) return false;
    j->io = IO_WRITE;
    return ditto_pcm_media_write_planned(&j->media,&j->alloc,src,&j->plan.full,j->revision);
}

static bool complete_write(Journal *j, const MediaJob *job)
{
    PagedLoop *p = j->p;
    PcmExtent *x = &j->extent;
    if (j->plan.strategy == DITTO_PCM_SPARSE) {
        if (!ditto_pcm_media_written_overlay(&j->media,&x->cow)) return false;
    } else {
        if (!ditto_pcm_media_written(&j->media,&x->base,&x->fmt) ||
            !ditto_pcm_cow_init(&x->cow,&x->base)) return false;
        x->shift = j->shift;
        x->scales = j->shift*0x1111u;
        x->bias = j->bias;
        x->wide_sample = j->wide_sample;
    }
    if (!set_extent(p,job->a,job->b,x,true)) return false;
    ++j->revision;
    ++j->map_epoch[job->a];
    written(j,job);
    return true;
}

static bool same_extent(const PcmExtent *a, const PcmExtent *b)
{
    if (a->bias!=b->bias || a->scales!=b->scales || a->wide_sample!=b->wide_sample ||
        a->fmt.mode!=b->fmt.mode || a->fmt.bits!=b->fmt.bits ||
        a->fmt.frames!=b->fmt.frames || a->fmt.bytes!=b->fmt.bytes ||
        a->fmt.pages!=b->fmt.pages || a->fmt.version!=b->fmt.version ||
        a->fmt.seed0!=b->fmt.seed0 || a->fmt.seed1!=b->fmt.seed1) return false;
    for (unsigned i=0; i<3; ++i) if (a->cow.base[i]!=b->cow.base[i]) return false;
    for (unsigned i=0; i<9; ++i) if (a->cow.overlays[i]!=b->cow.overlays[i]) return false;
    return true;
}

static bool read_group(Journal *j)
{
    PagedLoop *p = j->p;
    unsigned seq = p->produced;
    ReadPage *r = &p->read[seq%READ_RING];
    if (atomic_load_explicit(&p->requested,memory_order_relaxed)!=p->epoch) {
        if (p->voice && !r->short_tail) p->next_bank ^= 1u;
        p->voice = 0;
        return true;
    }
    unsigned g = p->next_group;
    if (!p->voice) {
        unsigned order = atomic_load_explicit(&p->priority,memory_order_acquire);
        r->short_tail = p->length-g*GROUP_FRAMES <= PAGE_WORDS;
        for (unsigned i=0; i<READ_VOICES; ++i)
            r->pcm[i] = r->short_tail ? p->tail_data[i] : p->read_data[p->next_bank][i];
        if (!r->short_tail) p->next_bank ^= 1u;
        r->valid = 0;
        r->group = g;
        r->epoch = p->epoch;
        p->read_order[0] = order&15;
        p->read_order[1] = (order>>4)&15;
        if (!(order & 0x1000u)) p->read_order[1] = p->read_order[0];
        else {
            PcmExtent current, trial;
            if (extent_at(p,p->read_order[0],g,&current) &&
                extent_at(p,p->read_order[1],g,&trial) && same_extent(&current,&trial))
                p->read_order[1] = (order>>8)&15;
        }
    }
    while (p->voice < READ_VOICES) {
        unsigned slot = p->voice++, v = p->read_order[slot];
        PcmExtent x, prev;
        if (slot && (v == p->read_order[0] || (p->unreadable & (1u<<v)))) continue;
        if (!extent_at(p,v,g,&x)) {
            if (!slot) return false;
            continue;
        }
        r->alias[v] = slot;
        r->tag[v] = j->stamp[v];
        r->valid |= 1u<<v;
        r->scales[slot] = x.scales;
        r->bias[slot] = x.bias;
        r->wide_sample[slot] = x.wide_sample;
        if (slot && extent_at(p,p->read_order[0],g,&prev) && same_extent(&prev,&x)) {
            r->alias[v] = 0;
            continue;
        }
        j->io = IO_READ;
        return ditto_pcm_media_read(&j->media,&x.base,&x.fmt,&x.cow,p->blocks,r->pcm[slot]);
    }
    for (unsigned v=0; v<VERSIONS; ++v) {
        if (r->valid & (1u<<v)) continue;
        PcmExtent other, loaded;
        if (!extent_at(p,v,g,&other)) continue;
        for (unsigned i=0; i<READ_VOICES; ++i) {
            unsigned u = p->read_order[i];
            if ((r->valid & (1u<<u)) && extent_at(p,u,g,&loaded) &&
                same_extent(&other,&loaded)) {
                r->alias[v] = r->alias[u];
                r->valid |= 1u<<v;
                r->tag[v] = j->stamp[v];
                break;
            }
        }
    }
    if (atomic_load_explicit(&p->requested,memory_order_relaxed)!=r->epoch) {
        if (!r->short_tail) p->next_bank ^= 1u;
        p->voice = 0;
        return true;
    }
    unsigned priority = atomic_load_explicit(&p->priority,memory_order_acquire);
    if (!(priority&0x1000u) &&
        !atomic_load_explicit(&p->saving,memory_order_acquire) &&
        !atomic_load_explicit(&p->unsaved,memory_order_acquire)) {
        unsigned current = priority&15u;
        if (current<VERSIONS &&
            !(atomic_load_explicit(&p->unreadable,memory_order_acquire)&(1u<<current)) &&
            j->stamp[current] ==
                atomic_load_explicit(&p->tags[current],memory_order_acquire) &&
            (!(r->valid&(1u<<current)) || r->tag[current]!=j->stamp[current])) {
            if (!r->short_tail) p->next_bank ^= 1u;
            p->voice = 0;
            return true;
        }
    }
    if (++p->next_group == p->groups) p->next_group = 0;
    p->voice = 0;
    atomic_store_explicit(&p->produced,seq+1,memory_order_release);
    if (p->warmup && !--p->warmup)
        atomic_store_explicit(&p->ready,p->epoch,memory_order_release);
    return true;
}

static bool preload_swap(Journal *j)
{
    PagedLoop *p = j->p;
    unsigned order = atomic_load_explicit(&p->priority,memory_order_acquire);
    unsigned old = order&15u, v = (order>>4)&15u;
    unsigned end = p->produced;
    for (unsigned i=p->consumed; i!=end; ++i) {
        ReadPage *r = &p->read[i%READ_RING];
        unsigned valid = atomic_load_explicit(&r->valid,memory_order_relaxed);
        if ((valid & (1u<<v)) && r->tag[v]==j->stamp[v]) continue;
        if (!(valid & (1u<<old)) || r->tag[old]!=j->stamp[old]) return false;
        PcmExtent x, prior;
        if (!extent_at(p,v,r->group,&x)) return false;
        if (extent_at(p,old,r->group,&prior) && same_extent(&prior,&x)) {
            atomic_store_explicit(&r->valid,1u<<old,memory_order_release);
            r->alias[v] = r->alias[old];
            r->tag[v] = j->stamp[v];
            atomic_fetch_or_explicit(&r->valid,1u<<v,memory_order_release);
            continue;
        }
        unsigned slot = r->alias[old]^1u;
        atomic_store_explicit(&r->valid,1u<<old,memory_order_release);
        r->alias[v] = slot;
        r->tag[v] = j->stamp[v];
        r->scales[slot] = x.scales;
        r->bias[slot] = x.bias;
        r->wide_sample[slot] = x.wide_sample;
        j->swap_page = r;
        j->swap_voice = v;
        j->io = IO_SWAP;
        return ditto_pcm_media_read(&j->media,&x.base,&x.fmt,&x.cow,p->blocks,r->pcm[slot]);
    }
    uint8_t state = SWAP_READING;
    atomic_compare_exchange_strong_explicit(&p->swapping,&state,SWAP_READY,
                                            memory_order_release,memory_order_relaxed);
    return true;
}

static bool recover_cache(Journal *j)
{
    PagedLoop *p = j->p;
    unsigned v = j->cache_voice;
    if (v>=2 || !p->run_count[v]) {
        p->ready = p->epoch;
        j->phase = JOURNAL_ONLINE;
        return true;
    }
    PcmExtent x;
    if (!extent_at(p,v,j->cache_group,&x)) return false;
    if (v == 1 &&
        !(atomic_load_explicit(&p->unreadable,memory_order_acquire)&1u)) {
        PcmExtent first;
        if (extent_at(p,0,j->cache_group,&first) && same_extent(&first,&x)) {
            unsigned start = j->cache_group*GROUP_FRAMES;
            unsigned frames = x.fmt.frames;
            __builtin_memcpy(p->cache[1].low+start,p->cache[0].low+start,
                             frames*sizeof(*p->cache[0].low));
            __builtin_memcpy(p->cache[1].high+start,p->cache[0].high+start,
                             frames*sizeof(*p->cache[0].high));
            if (++j->cache_group == p->groups) {
                j->cache_group = 0;
                ++j->cache_voice;
            }
            return true;
        }
    }
    j->io = IO_CACHE;
    j->shift = x.scales;
    j->bias = x.bias;
    j->wide_sample = x.wide_sample;
    return ditto_pcm_media_read(&j->media,&x.base,&x.fmt,&x.cow,p->blocks,p->buffer[0]);
}

static bool complete_io(Journal *j, MediaJob *job)
{
    PagedLoop *p = j->p;
    Transfer io = j->io;
    if (io == IO_RECYCLE) {
        int status = p->recycler->poll();
        if (!status) return j->now-j->since < p->recycler->timeout;
        j->io = IO_NONE;
        if (status == BLOCK_ERASE_FAILURE) return retire_block(j,j->recycling);
        if (status!=1) return false;
        p->scanned = 0;
        return ditto_pcm_row_bind(&j->alloc,j->recycling,p->blocks,true);
    }
    int result = ditto_pcm_media_service(&j->media);
    if (!result) return true;
    j->io = IO_NONE;
    if (result<0) {
        ditto_pcm_media_reset(&j->media);
        if (io==IO_READ && j->last_status==PAGE_OBSOLETE_READ) {
            ReadPage *r = &p->read[p->produced%READ_RING];
            if (!r->short_tail) p->next_bank ^= 1u;
            p->voice = 0;
            return true;
        }
        if (j->last_status==PAGE_ECC_FAILURE) {
            if (io==IO_SWAP) {
                atomic_fetch_or(&p->unreadable,1u<<j->swap_voice);
                uint8_t state = SWAP_READING;
                atomic_compare_exchange_strong(&p->swapping,&state,SWAP_READY);
                return true;
            }
            unsigned order = atomic_load_explicit(&p->priority,memory_order_acquire);
            unsigned v = io==IO_CACHE ? j->cache_voice : p->read_order[1];
            if ((io==IO_CACHE || (io==IO_READ && p->voice==2)) &&
                v!=(order&15u) && (!(order&0x1000u) || v!=((order>>4)&15u))) {
                atomic_fetch_or(&p->unreadable,1u<<v);
                if (io==IO_CACHE) {
                    if (v==0) j->cache_group = 0;
                    ++j->cache_voice;
                } else p->read[p->produced%READ_RING].valid &= ~(1u<<v);
                return true;
            }
        }
        if (io==IO_WRITE && j->last_status==PAGE_PROGRAM_FAILURE &&
            retire_block(j,j->alloc.block) && ++j->attempts<=2) return true;
        return false;
    }
    if (io == IO_WRITE && (!job || !complete_write(j,job))) return false;
    if (io == IO_SWAP)
        atomic_fetch_or_explicit(&j->swap_page->valid,1u<<j->swap_voice,memory_order_release);
    if (io == IO_CACHE) {
        CachedPcm *c = &p->cache[j->cache_voice];
        unsigned start = j->cache_group*GROUP_FRAMES;
        for (unsigned i=0; i<j->media.format.frames; ++i) {
            int64_t value = decoded_pcm(p->buffer[0][i],j->shift,j->bias,j->wide_sample,i);
            c->low[start+i] = (int32_t)value;
            c->high[start+i] = (int8_t)(value>>32);
        }
        if (++j->cache_group == p->groups) {
            j->cache_group = 0;
            ++j->cache_voice;
        }
    }
    ditto_pcm_media_reset(&j->media);
    return true;
}

static bool media_job(Journal *j, MediaJob *job)
{
    PagedLoop *p = j->p;
    unsigned a = job->a, b = job->b;
    switch (job->kind) {
    case RESET_MAPS:
        reset_reader(p,0);
        p->length = p->groups = p->warmup = 0;
        p->ready = p->epoch;
        p->unreadable = 0;
        for (unsigned i=0; i<VERSIONS; ++i) {
            p->run_count[i] = p->extra_count[i] = 0;
            j->stamp[i] = 0;
        }
        ++j->revision;
        for (unsigned i=0; i<VERSIONS; ++i) ++j->map_epoch[i];
        p->resetting_maps = false;
        break;
    case DROP_MAP:
        atomic_fetch_and(&p->unreadable,~(1u<<a));
        p->run_count[a] = p->extra_count[a] = 0;
        j->stamp[a] = 0;
        ++j->revision;
        ++j->map_epoch[a];
        break;
    case CLONE_MAP:
        atomic_fetch_and(&p->unreadable,~(1u<<a));
        for (unsigned i=0; i<p->run_count[b]; ++i) *run_at(p,a,i) = *run_at(p,b,i);
        for (unsigned i=0; i<p->extra_count[b]; ++i) p->extra[a][i] = p->extra[b][i];
        p->run_count[a] = p->run_count[b];
        p->extra_count[a] = p->extra_count[b];
        j->stamp[a] = job->value;
        ++j->revision;
        ++j->map_epoch[a];
        break;
    case WRITE_CACHE:
    case WRITE_TAIL:
    case WRITE_GROUP:
        return write_group(j,job);
    case SAVE_MODE: {
        if (p->readonly) { --p->unsaved; break; }
        int bank = df_journal_current(&j->log);
        uint32_t room = bank<0 || j->log.banks[bank].damaged ? 0u :
            (bank+1u)*DF_BANK_BYTES-j->log.banks[bank].next;
        if (room >= 32u) {
            j->saving = j->mode_write = true;
            j->switching = false;
            j->length = 8;
            if (!df_journal_begin(&j->log,DF_DELTA,8,map_source,save_stable,j))
                return false;
        } else {
            MediaJob snapshot = {SAVE_PAIR,p->current,p->alternate,
                p->length | (j->saved.value & (3u<<24)),
                p->peak[p->current],p->peak[p->alternate],0};
            if (!start_save(j,snapshot)) return false;
        }
        return true;
    }
    case SAVE_PAIR:
        if (!p->length && job->value) {
            p->length = job->value&0xffffffu;
            p->groups = group_count(p->length);
            bool pinned = p->pinned;
            reset_reader(p,pinned ? CACHE_GROUPS : 0);
            p->next_bank = pinned ? 1 : 0;
        }
        if (p->readonly) { --p->unsaved; break; }
        if (df_journal_current(&j->log)>=0 && !j->retired_dirty &&
            job->a==j->saved.a && job->b==j->saved.b &&
            job->value==j->saved.value &&
            job->peak==j->saved.peak &&
            job->alternate_peak==j->saved.alternate_peak &&
            p->block_cursor==j->saved_cursor &&
            j->map_epoch[job->a]==j->saved_epoch[0] &&
            j->map_epoch[job->b]==j->saved_epoch[1]) {
            --p->unsaved;
            break;
        }
        if (!start_save(j,*job)) return false;
        return true;
    case REWIND:
        reset_reader(p,a);
        p->epoch = job->value;
        if (p->length>CACHE_FRAMES) p->warmup = 1;
        else p->ready = p->epoch;
        break;
    }
    finish_job(p);
    return true;
}

static bool warm_step(Journal *j)
{
    PagedLoop *p = j->p;
    if (!j->warm_block) {
        if (!p->warm_claim || !p->warm_busy ||
            (j->alloc.block ? j->alloc.next_page < p->warm_at : (p->length || p->readonly)) ||
            j->alloc.closed || j->warm_done) return true;
        for (unsigned i=0; i<BLOCK_WORDS; ++i) p->live[i]=p->protected[i];
        for (unsigned v=0; v<VERSIONS; ++v) mark_map(p,v,p->live);
        uint32_t b=p->block_cursor;
        for (unsigned i=0; i<p->blocks; ++i) {
            if (marked(p->permitted,b) && !marked(p->live,b) &&
                !marked(p->quarantined,b)) {
                j->warm_block=b;
                break;
            }
            b=(b+1u)%p->blocks;
        }
        if (!j->warm_block) {
            j->warm_done=true;
            return true;
        }
    }
    ProbeStatus status=p->warm_claim(j->warm_block);
    if (status==PROBE_ERROR) return false;
    if (status!=PROBE_BUSY) {
        if (status==PROBE_BAD) mark(p->quarantined,j->warm_block);
        j->warm_done=status!=PROBE_BAD;
        j->warm_block=0;
    }
    return true;
}

static bool worker_step(Journal *j)
{
    PagedLoop *p = j->p;
    if (j->warm_owner!=j->alloc.block && !j->warm_block) {
        j->warm_owner=j->alloc.block;
        j->warm_done=false;
    }
    if (j->warm_block && p->warm_busy && p->warm_busy())
        return warm_step(j);
    unsigned done = p->done;
    MediaJob *job = done != atomic_load_explicit(&p->sent,memory_order_acquire) ?
                    &p->job[done%JOB_COUNT] : NULL;
    if (j->io != IO_NONE) return complete_io(j,job);
    if (j->claiming && !j->warm_block) return job && write_group(j,job);
    if (!j->claiming && j->phase == JOURNAL_SCAN) {
        if (df_journal_current(&j->log)<0) {
            int result = df_journal_commission_step(&j->log);
            if (result<=0) return result==0;
        }
        if (p->length && p->length<=CACHE_FRAMES) return recover_cache(j);
        if (p->warmup) return read_group(j);
        j->phase = JOURNAL_ONLINE;
        return true;
    }
    unsigned swap = atomic_load_explicit(&p->swapping,memory_order_acquire);
    if (!j->claiming && swap && !p->voice)
        return swap==SWAP_READY || preload_swap(j);
    unsigned seq = p->produced, depth = seq-p->consumed;
    bool ahead = p->length>CACHE_FRAMES &&
        p->epoch==atomic_load_explicit(&p->requested,memory_order_relaxed) &&
        (depth<READ_AHEAD ||
        (depth==READ_AHEAD && (p->length-p->next_group*GROUP_FRAMES<=PAGE_WORDS ||
         p->read[(seq-1u)%READ_RING].short_tail || p->read[(seq-2u)%READ_RING].short_tail)));
    if (ahead && !p->next_bank && p->length-p->next_group*GROUP_FRAMES>PAGE_WORDS &&
        atomic_load_explicit(&p->pinned,memory_order_acquire)) ahead = false;
    bool audio_read = (!job || (job->kind!=REWIND && job->kind!=RESET_MAPS)) &&
        (p->voice || (ahead && (p->warmup || p->editing != p->next_group+1) &&
        (!job || j->saving || job->kind==SAVE_PAIR ||
         ((job->kind==WRITE_GROUP || job->kind==DROP_MAP) && p->next_group!=job->b))));
    if (j->claiming && j->warm_block)
        return audio_read ? read_group(j) : warm_step(j);
    if (j->warm_block && p->warm_busy &&
        (!j->alloc.block || j->alloc.closed || j->alloc.next_page >= 60u) &&
        !audio_read) return warm_step(j);
    if (audio_read) return read_group(j);
    if (j->saving) {
        bool pending = j->log.pending;
        unsigned completed = j->flash.completed_programs+j->flash.completed_erases;
        int result = df_journal_service(&j->log);
        if (result<0) return false;
        if (j->log.pending) {
            if (!pending || j->flash.completed_programs+j->flash.completed_erases!=completed)
                j->flash_since = j->now;
            else if (j->now-j->flash_since > 40u*p->port.timeout) return false;
        }
        if (result) {
            if (!j->mode_write) {
                if (!j->switching) protect_pair(p,&j->pair);
                j->saved = j->pair;
                j->saved_epoch[0] = j->map_epoch[j->pair.a];
                j->saved_epoch[1] = j->map_epoch[j->pair.b];
                j->saved_cursor = p->block_cursor;
                j->retired_dirty = false;
            }
            if (job && job->kind == SAVE_MODE)
                p->led_pulse = atomic_load_explicit(&p->single_tap,memory_order_relaxed) ? 3005 : 2005;
            j->mode_write = j->saving = false;
            --p->unsaved;
            finish_job(p);
        }
        return true;
    }
    if (!job && j->phase==JOURNAL_ONLINE && !j->saving && !j->warm_done &&
        (j->alloc.block ? j->alloc.next_page>=p->warm_at : (!p->length && !p->readonly)))
        return warm_step(j);
    return !job || media_job(j,job);
}

static JournalPhase journal_service(Journal *j, PagedLoop *p, Looper *e, uint32_t now)
{
    (void)e;
    j->now = now;
    if (j->phase!=JOURNAL_FAULT && !worker_step(j)) j->phase = JOURNAL_FAULT;
    j->busy = p->active = j->io!=IO_NONE || j->saving || j->claiming;
    return j->phase;
}
