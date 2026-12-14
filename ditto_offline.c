#define DITTO_OFFLINE 1
#define DITTO_FLEXNVM_ENABLE_MUTATIONS 1
#include "ditto_custom.c"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

static PagedLoop pages;
static Journal logbook;
static Looper engine;
static uint32_t allowed[BLOCK_WORDS], bad[BLOCK_WORDS];
static unsigned blocks = NAND_BLOCKS;
static int32_t (*medium)[2*PAGE_WORDS];
static bool large;
static unsigned rows[MAX_BLOCKS], reads, programs, erases, fail_program, fail_erase;
static unsigned fail_read, fail_row;
static bool fail_swap;
static unsigned now, busy, pending_row, erasing;
static unsigned raw_reads, raw_busy, erase_busy, marker_row;
static unsigned read_delay=9, program_delay=75, erase_delay=280;
static BlockProbe scan, warm_scan;
static unsigned warm_scan_started, warm_scan_reads;
static bool warm_calibrated;
static uint32_t claimed[BLOCK_WORDS], warm_block;
static ProbeStatus warm_status;
static bool warm_mode;
static unsigned injected_marker_row, slow_second_block;
static int32_t *target;
static bool writing;
static int32_t adc_delay[CODEC_LATENCY];
static unsigned adc_index, boot_reads;

static bool page_start(void *ctx,uint32_t row,int32_t *buf,bool write)
{
    (void)ctx;
    assert(!busy && !raw_busy && !erasing && row>=64 && row/64<blocks && row/64!=blocks/2);
    pending_row=row;
    target=buf;
    writing=write;
    busy=write ? program_delay : read_delay;
    if (write) ++programs;
    else ++reads;
    return true;
}

static int page_poll(void *ctx)
{
    (void)ctx;
    assert(busy);
    if (--busy) return 0;
    if (writing) {
        if (fail_program) { --fail_program; return PAGE_PROGRAM_FAILURE; }
        memcpy(medium[pending_row],target,2048u<<large);
    } else {
        if (fail_read && (!fail_row || pending_row==fail_row) &&
            (!fail_swap || logbook.io==IO_SWAP)) {
            --fail_read;
            return PAGE_ECC_FAILURE;
        }
        memcpy(target,medium[pending_row],2048u<<large);
    }
    return 1;
}

static PageAdapter adapter;
static int32_t native[1024];
static volatile uint32_t sram[2048];
static VirtualPagePair pair;

static bool native_start(uint32_t row,int32_t *buf,unsigned words,bool write)
{
    assert(words==1024 && large);
    return page_start(NULL,row,buf,write);
}

static int native_poll(void)
{
    int status=page_poll(NULL);
    if (status==1) {
        int32_t *pcm=writing ? target : medium[pending_row];
        virtual_transfer(&pair,sram,pcm,true);
        assert(sram[0]==UINT32_MAX && sram[512]==UINT32_MAX &&
               sram[virtual_offset(&pair,4096)/4]==UINT32_MAX);
        virtual_transfer(&pair,sram,writing ? medium[pending_row] : target,false);
    }
    return status;
}

static bool port_start(void *ctx,uint32_t row,int32_t *buf,bool write)
{
    return large ? adapter_start(&adapter,row,buf,write) : page_start(ctx,row,buf,write);
}

static int port_poll(void *ctx) { return large ? adapter_poll(&adapter) : page_poll(ctx); }

static int raw_page(uint32_t row,bool *marker)
{
    assert(!busy && !erasing && row>=64 && row/64<blocks && row/64!=blocks/2);
    if (!raw_busy) {
        ++raw_reads;
        raw_busy=slow_second_block && row/64u==2u ? slow_second_block : read_delay;
        pending_row=row;
        return 2;
    }
    assert(row==pending_row);
    if (--raw_busy) return 2;
    *marker=row==marker_row;
    return row%64>=rows[row/64];
}

static ProbeStatus warm_claim(uint32_t b)
{
    if (!warm_calibrated && !warm_scan.block) {
        warm_scan_started=now;
        warm_scan_reads=raw_reads;
    }
    ProbeStatus status=probe_block(&warm_scan,b,2,raw_page);
    if (status==PROBE_ERASED || status==PROBE_DIRTY) {
        if (status==PROBE_ERASED && !warm_calibrated) {
            unsigned count=raw_reads-warm_scan_reads;
            if (count) {
                unsigned duration=(now-warm_scan_started)/count;
                unsigned lead=2u*(duration/16u + !!(duration%16u)) + 8u;
                pages.warm_at=64u-(lead>56u ? 56u : lead);
                warm_calibrated=true;
            }
        }
        warm_block=b;
        warm_status=status;
    }
    return status;
}

static bool warm_busy(void) { return raw_busy!=0; }

static ProbeStatus claim(uint32_t b)
{
    if (warm_block==b) {
        warm_block=0;
        mark(claimed,b);
        return warm_status;
    }
    if (marked(claimed,b)) return PROBE_DIRTY;
    ProbeStatus result=probe_block(&scan,b,2,raw_page);
    if (result==PROBE_ERASED || result==PROBE_DIRTY) mark(claimed,b);
    return result;
}

static bool reserve(uint32_t row)
{
    assert(marked(claimed,row/64) && !marked(pages.quarantined,row/64));
    assert(rows[row/64]==row%64);
    ++rows[row/64];
    return true;
}
static bool quarantine(uint32_t b) { mark(pages.quarantined,b); return true; }
static bool erase_start(uint32_t b)
{
    assert(!busy && !raw_busy && !erasing && b && b!=blocks/2 && rows[b]);
    assert(marked(pages.owned,b) && !marked(pages.protected,b) && !marked(pages.live,b));
    erasing=b;
    erase_busy=erase_delay;
    ++erases;
    return true;
}
static int erase_poll(void)
{
    assert(erasing);
    if (--erase_busy) return 0;
    unsigned b=erasing;
    erasing=0;
    if (fail_erase) { --fail_erase; return BLOCK_ERASE_FAILURE; }
    rows[b]=0;
    return 1;
}
static const BlockRecycler recycler={erase_start,erase_poll,1000};
static bool supply_ok(void *ctx) { (void)ctx; return true; }
static bool window(void *ctx,bool erase) { (void)ctx; (void)erase; return true; }

static void step(void)
{
    JournalPhase phase=journal_service(&logbook,&pages,&engine,++now);
    if (phase==JOURNAL_FAULT || pages.failed) {
        fprintf(stderr,"fault t=%u mode=%d frame=%u io=%u op=%d queue=%u/%u group=%u voice=%u runs=%u/%u/%u\n",
            now,engine.transport.mode,engine.clock,logbook.io,logbook.media.phase,pages.done,pages.sent,
            pages.next_group,pages.voice,pages.run_count[0],pages.run_count[1],pages.run_count[2]);
        abort();
    }
}

static void drain(void)
{
    unsigned n=0;
    do {
        step();
        assert(++n<200000);
    } while (logbook.phase!=JOURNAL_ONLINE || logbook.busy || pages.done!=pages.sent ||
             (pages.length>CACHE_FRAMES && pages.produced-pages.consumed<(pages.pinned ? 1u : READ_AHEAD)));
}

static bool boot(void)
{
    busy=erasing=raw_busy=erase_busy=0;
    scan=warm_scan=(BlockProbe){0};
    warm_block=0;
    warm_calibrated=false;
    memset(claimed,0,sizeof claimed);
    adapter=(PageAdapter){.start=native_start,.poll=native_poll,.words=1024,.blocks=blocks,
        .buffer=native,.program_status_checked=true,.direct_buffer=true};
    memset(adc_delay,0,sizeof adc_delay);
    adc_index=0;
    assert(paged_init_pool(&pages,&engine,(PageRegion){NULL,blocks-2},blocks,large,allowed,bad,
        (PagePort){NULL,port_start,port_poll,1000},MAX_FRAMES,46875,94));
    engine.input_latency=CODEC_LATENCY;
    pages.reserve_row=reserve;
    pages.claim=claim;
    pages.warm_claim=warm_mode ? warm_claim : NULL;
    pages.warm_busy=warm_mode ? warm_busy : NULL;
    pages.quarantine=quarantine;
    pages.recycler=&recycler;
    assert(journal_init(&logbook,&pages,0xa5640000|blocks));
    assert(df_prepare(&logbook.flash,true,supply_ok,window,NULL));
    if (!journal_mount(&logbook,&engine)) return false;
    unsigned before=reads;
    drain();
    boot_reads=reads-before;
    return true;
}

static void fresh(void)
{
    memset(df_image,255,sizeof df_image);
    memset(rows,0,sizeof rows);
    memset(allowed,0,sizeof allowed);
    for (unsigned i=1;i<blocks;++i) if (i!=blocks/2) mark(allowed,i);
    reads=programs=erases=now=raw_reads=0;
    marker_row=injected_marker_row;
    assert(boot());
}

static int32_t signal_at(unsigned n, unsigned type)
{
    uint32_t x=n+0x9e3779b9u;
    x^=x>>16; x*=0x7feb352du; x^=x>>15; x*=0x846ca68bu; x^=x>>16;
    switch (type) {
    case 0: return (int32_t)x;
    case 1: return (int32_t)(x & ~255u);
    case 2: return (int32_t)x>>8;
    case 3: return 0;
    case 4: return 1073741824;
    case 5: return (int32_t)(n*54321u);
    case 6: return (int32_t)(x>>16);
    case 7: return (int32_t)(n*539871u+(x&511u));
    default: return (int32_t)(n*n*733u+(x&255u));
    }
}

// Independent reference for the sample sent to the 32-bit SAI register.
static int32_t dac_ref(int64_t x)
{
    return x>INT32_MAX ? INT32_MAX : x<INT32_MIN ? INT32_MIN : (int32_t)x;
}

static int32_t tick(int32_t sample,bool high)
{
    int32_t delayed=adc_delay[adc_index];
    adc_delay[adc_index]=sample;
    if (++adc_index==CODEC_LATENCY) adc_index=0;
    int32_t result=paged_frame(&pages,&engine,delayed,high,INT32_MAX);
    step();
    step();
    return result;
}

static void record(unsigned n,unsigned type)
{
    for (unsigned i=0;i<n+94u;++i)
        tick(signal_at(i,type),i>=110 && (i<n || n==MAX_FRAMES));
    assert((engine.transport.mode==LOOP_PLAY || engine.transport.mode==LOOP_STOP) && engine.transport.length==n);
    drain();
    assert(programs<=raw_pages(n,large) && !erases);
}

static void verify(unsigned n,unsigned type)
{
    assert(boot() && engine.transport.mode==LOOP_STOP && engine.transport.length==n);
    for (unsigned i=0;i<n+93u+512u;++i) {
        int32_t out=tick(0,i>=110);
        if (i>=93 && out!=signal_at((i-93)%n,type)) {
            fprintf(stderr,"mismatch at %u of %u mode=%u got=%d want=%d stalls=%u phase=%u\n",
                i-93,n,type,out,signal_at((i-93)%n,type),pages.underruns,engine.transport.phase);
            abort();
        }
    }
    assert(!pages.underruns && !pages.sum_saturations && !engine.audio.clipped_frames);
}

static void run_ticks(unsigned n,int32_t x,bool high)
{
    while (n--) tick(x,high);
}

static void audio_test(void)
{
    enum { N=46875 };
    static int32_t dsp[N];
    fresh();
#ifdef DITTO_OEM_INPUT
    DittoInputSampleHistory reference={.input_threshold=0x0732ae18,.secondary_gain=0x0ccccccd,
        .weight_increment=(INT32_MAX-1)/23+1,.weight_decay=0x7fdfd2c5,.fade_length=2344,.history_capacity=23};
#endif
    for (unsigned i=0;i<N+94;++i) {
        uint32_t left=(uint32_t)signal_at(i,0)>>(i%10000<500 ? 0 : 6);
        uint32_t right=(uint32_t)signal_at(i+1,0);
        int32_t sample=codec_input(left,right);
#ifdef DITTO_OEM_INPUT
        assert(sample==pcm24(process_input_sample_history(&reference,(int32_t)~left,(int32_t)(right+1u))));
#endif
        if (i>=CODEC_LATENCY && i<N+CODEC_LATENCY) dsp[i-CODEC_LATENCY]=sample;
        paged_frame(&pages,&engine,sample,i>=110 && i<N,INT32_MAX);
        step();
        step();
    }
    drain();
    unsigned prefetch=reads;
    assert(boot() && engine.transport.length==N);
    for (unsigned i=0;i<N+93+512;++i) {
        int32_t sample=tick(0,i>=110);
        if (i>=93) assert(sample==dsp[(i-93)%N]);
    }
    assert(!pages.underruns && !engine.audio.clipped_frames);
    printf("codec 2 ADC N=%u P=%u boot=%u play=%u\n",N,programs,boot_reads,reads-prefetch-boot_reads);
    for (unsigned i=0;i<100000;++i) {
        int32_t low=signal_at(i,0), packed;
        int8_t high=(int8_t)(i&255u);
        int64_t x=wide_pcm(low,high);
        unsigned s=shift_pcm(&packed,&low,&high,1,NULL,true,NULL);
        assert(s<=8);
        int64_t decoded=(int64_t)packed*(1u<<s);
        assert(llabs(decoded-x)<=(1u<<s)-1);
        uint32_t gain=i%5u ? (uint32_t)signal_at(i+31,0)&INT32_MAX : INT32_MAX;
        int64_t y=scale_audio(decoded,gain);
        assert(output_gain(decoded,gain)==dac_ref(y));
        if (gain==INT32_MAX) assert(y==decoded);
        else {
            __int128 full=(__int128)decoded*gain;
            __int128 error=full-(__int128)y*2147483648u;
            assert(error>=-1073741824 && error<=1073741824);
        }
        int32_t values[4], dst[4], bias=signal_at(i+9,0);
        int8_t upper[4];
        int64_t lo=INT64_MAX, hi=INT64_MIN;
        for (unsigned k=0;k<4;++k) {
            values[k]=signal_at(i+3*k,0);
            upper[k]=(int8_t)(high+(int)((i+k)%(1u<<(i%9))));
            int64_t value=wide_pcm(values[k],upper[k]);
            if (value<lo) lo=value;
            if (value>hi) hi=value;
        }
        s=shift_pcm(dst,values,upper,4,&bias,true,NULL);
        assert(s<=8);
        for (unsigned k=0;k<4;++k) {
            int64_t got=(int64_t)dst[k]*(1u<<s)+(int64_t)bias*256;
            int64_t err=llabs(got-wide_pcm(values[k],upper[k]));
            if (hi-lo<=UINT32_MAX-255u) assert(!err);
            assert(got>=-(INT64_C(1)<<39) && got<(INT64_C(1)<<39));
            assert(err<=(int64_t)((1u<<s)-1));
            if (dst[k]!=INT32_MAX && got+((int64_t)1<<s)<(INT64_C(1)<<39)) {
                assert(2*err<=(1u<<s));
                if (2*err==(1u<<s)) assert(!(dst[k]&1));
            }
        }
    }
}

static void dub(unsigned n,int32_t layer)
{
    fresh();
    record(n,0);
    run_ticks(15500,0,true);
    if (engine.transport.mode == LOOP_STOP) {
        run_ticks(200,0,false);
        run_ticks(400,0,true);
        run_ticks(15500,0,true);
    }
    assert(engine.transport.mode == LOOP_PLAY);
    unsigned start=engine.transport.phase, before=programs;
    unsigned phrases=logbook.flash.completed_programs;
    run_ticks(200,0,false);
    assert(engine.transport.mode==LOOP_DUB);
    run_ticks(400,0,true);
    if (layer) tick(layer,true);
    run_ticks(16000,0,true);
    run_ticks(200,0,false);
    run_ticks(3000,0,true);
    drain();
    printf("DUB n=%u start=%u add=%d prog=%u under=%u rej=%u runs=%u extra=%u\n",
        n,start,layer,programs-before,pages.underruns,pages.rejected,
        pages.run_count[pages.current],pages.extra_count[pages.current]);
    assert(engine.transport.mode==LOOP_PLAY && engine.transport.can_undo==!!layer);
    assert(programs-before==!!layer);
    if (!layer) assert(logbook.flash.completed_programs==phrases);
    unsigned changed=(start+600u)%n;
    unsigned stalls=pages.underruns;
    assert(boot() && engine.transport.can_undo==!!layer);
    for (unsigned g=0;g<pages.groups;++g) {
        PcmExtent x;
        int32_t pcm[GROUP_FRAMES];
        assert(extent_at(&pages,pages.current,g,&x));
        if (layer && g==changed/GROUP_FRAMES) {
            unsigned page=changed%GROUP_FRAMES/(PAGE_WORDS<<large);
            unsigned row=ditto_pcm_cow_page(&x.cow,page);
            assert(row && marked(pages.protected,row/64));
        }
        DittoPcmMedia *m=&logbook.media;
        assert(ditto_pcm_media_read(m,&x.base,&x.fmt,&x.cow,blocks,pcm));
        int status;
        do status=ditto_pcm_media_service(m); while(!status);
        assert(status==1);
        for (unsigned k=0;k<x.fmt.frames;++k) {
            unsigned i=g*GROUP_FRAMES+k;
            int64_t expected=(int64_t)signal_at(i,0)+(i==changed ? layer : 0);
            assert(!x.bias && !x.scales);
            assert(decoded_pcm(pcm[k],x.scales,x.bias,x.wide_sample,k)==expected);
        }
        ditto_pcm_media_reset(m);
    }
    if (!layer) { assert(!stalls); return; }
    run_ticks(200,0,false);
    run_ticks(16000,0,true);
    before=programs;
    for (unsigned k=0;k<2;++k) {
        run_ticks(61300,0,false);
        run_ticks(16000,0,true);
        drain();
        assert(engine.transport.can_redo==(k==0));
        assert(programs==before);
        printf("hold %u stalls=%u\n",k,pages.underruns);
        stalls+=pages.underruns;
        assert(boot() && engine.transport.can_redo==(k==0));
        run_ticks(200,0,false);
        run_ticks(16000,0,true);
    }
    assert(!stalls);
}

static unsigned continuous(unsigned n,unsigned layer)
{
    fresh();
    record(n,2);
    if (engine.transport.mode==LOOP_STOP) {
        run_ticks(15500,0,true);
        run_ticks(200,0,false);
    }
    run_ticks(15500,0,true);
    unsigned start=engine.transport.phase, before=programs;
    unsigned length=n<16000 ? 16300 : n+n/3;
    run_ticks(200,layer,false);
    run_ticks(length-200,layer,true);
    run_ticks(200,0,false);
    run_ticks(n+1000,0,true);
    drain();
    printf("multi n=%u start=%u add=%u prog=%u under=%u rej=%u clips=%u\n",
        n,start,layer,programs-before,pages.underruns,pages.rejected,engine.audio.clipped_frames);
    assert(engine.transport.mode==LOOP_PLAY && engine.transport.can_undo);
    assert(!pages.underruns && !pages.sum_saturations);
    if (layer==1000u) assert(!engine.audio.clipped_frames);
    if (layer==1500000000u) assert(engine.audio.clipped_frames);
    assert(boot() && engine.transport.can_undo);
    for (unsigned g=0;g<pages.groups;++g) {
        PcmExtent x;
        int32_t pcm[GROUP_FRAMES];
        assert(extent_at(&pages,pages.current,g,&x));
        DittoPcmMedia *m=&logbook.media;
        assert(ditto_pcm_media_read(m,&x.base,&x.fmt,&x.cow,blocks,pcm));
        int status;
        do status=ditto_pcm_media_service(m); while(!status);
        assert(status==1);
        for (unsigned k=0;k<x.fmt.frames;++k) {
            unsigned i=g*GROUP_FRAMES+k;
            unsigned layers=length/n+((i+n-start)%n<length%n);
            int64_t expected=signal_at(i,2)+(int64_t)layer*layers;
            unsigned shift=sample_shift(x.scales,k);
            int64_t got=decoded_pcm(pcm[k],x.scales,x.bias,x.wide_sample,k);
            if (llabs(got-expected)>(int64_t)layers*((1u<<shift)-1u)) {
                fprintf(stderr,"multi mismatch at %u got %lld expected %lld shift=%u\n",
                    i,(long long)got,(long long)expected,shift);
                abort();
            }
        }
        ditto_pcm_media_reset(m);
    }
    return start;
}

static void sounding_hold(void)
{
    unsigned lengths[]={4097,4200,4608,4609,5001,6144,8200,10000,16384,23437,
                        46875,60000,60938,62600,94000,234375};
    unsigned longest=0, maximum=0;
    for (unsigned k=0;k<sizeof lengths/sizeof *lengths;++k) {
        unsigned n=lengths[k], origin=continuous(n,1000);
        unsigned length=n<16000 ? 16300 : n+n/3;
        run_ticks(200,0,false);
        run_ticks(16000,0,true);
        for (unsigned pass=0;pass<2;++pass) {
            unsigned start=engine.transport.phase, before=programs, wait=0;
            bool changed=false;
            for (unsigned i=0;i<77300;++i) {
                unsigned pos=(start+i)%n;
                assert(engine.transport.phase==pos);
                int32_t out=tick(i<61300 ? 537 : 0,i>=61300);
                if (pages.swapping) ++wait;
                if (engine.transport.can_redo!=!!pass) changed=true;
                unsigned layers=length/n+((pos+n-origin)%n<length%n);
                int32_t base=signal_at(pos,2), mixed=base+1000*layers;
                if (!changed || pages.swapping) assert(out==(pass ? base : mixed));
                else if (!engine.switch_fade) assert(out==(pass ? mixed : base));
                else assert(out>=base-1 && out<=mixed+1);
            }
            drain();
            assert(changed && !pages.underruns && !pages.rejected && !pages.unsaved);
            assert(engine.transport.can_redo==!pass && !pages.pending);
            if (wait>longest) longest=wait;
            if (programs-before>maximum) maximum=programs-before;
        }
    }
    printf("32 sounding holds, max wait=%u frames, max trial PROGRAM=%u\n",longest,maximum);
}

static void headroom(void)
{
    enum { N=32768, LAYERS=16 };
    fresh();
    record(N,2);
    uint32_t before=programs;
    int64_t total=0;
    unsigned biased=0;
    for (unsigned pass=0;pass<LAYERS;++pass) {
        int32_t add=pass<LAYERS/2 ? 1500000000 : -1500000000;
        if (engine.transport.mode==LOOP_STOP) run_ticks(200,0,false);
        run_ticks(N-engine.transport.phase,0,true);
        assert(!engine.transport.phase);
        run_ticks(200,add,false);
        run_ticks(N-200,add,true);
        run_ticks(200,0,false);
        run_ticks(4000,0,true);
        drain();
        total+=add;
        assert(!pages.underruns && !pages.sum_saturations && engine.audio.wet_level_q31==INT32_MAX);
        assert(boot() && engine.transport.can_undo);
        for (unsigned g=0;g<pages.groups;++g) {
            PcmExtent x;
            int32_t pcm[GROUP_FRAMES];
            assert(extent_at(&pages,pages.current,g,&x));
            biased+=x.bias!=0;
            DittoPcmMedia *m=&logbook.media;
            assert(ditto_pcm_media_read(m,&x.base,&x.fmt,&x.cow,blocks,pcm));
            int status;
            do status=ditto_pcm_media_service(m); while(!status);
            assert(status==1);
            for (unsigned k=0;k<GROUP_FRAMES;++k) {
                int64_t decoded=decoded_pcm(pcm[k],x.scales,x.bias,x.wide_sample,k);
                assert(decoded==total+signal_at(g*GROUP_FRAMES+k,2));
            }
            ditto_pcm_media_reset(m);
        }
        unsigned clips=0;
        for (unsigned i=0;i<N+93+256;++i) {
            int32_t out=tick(0,i>=110);
            if (i<93) continue;
            int64_t sample=total+signal_at((i-93)%N,2);
            assert(out==dac_ref(sample) && engine.audio.wet_level_q31==INT32_MAX);
            clips+=sample!=out;
        }
        assert(!pages.underruns && engine.audio.clipped_frames==clips);
    }
    assert(!total && biased && programs-before<=LAYERS*raw_pages(N,large));
    printf("16 DUBs with reset, %u exact values, bias groups=%u P=%u E=%u\n",
           LAYERS*N,biased,programs-before,erases);
}

static void recovery_test(void)
{
    fresh();
    record(46875,0);
    run_ticks(15500,0,true);
    unsigned phase=engine.transport.phase, before=programs;
    unsigned offset=logbook.log.banks[0].next;
    static uint8_t prior[DF_BYTES],after[DF_BYTES];
    memcpy(prior,df_image,DF_BYTES);
    run_ticks(200,0,false);
    run_ticks(400,0,true);
    tick(1,true);
    run_ticks(16000,0,true);
    run_ticks(200,0,false);
    run_ticks(3000,0,true);
    drain();
    unsigned end=logbook.log.banks[0].next;
    assert(end-offset==64 && programs-before==1);
    memcpy(after,df_image,DF_BYTES);
    for (unsigned cut=offset;cut<=end;++cut) {
        memcpy(df_image,prior,DF_BYTES);
        memcpy(df_image+offset,after+offset,cut-offset);
        assert(boot() && engine.transport.can_undo==(cut==end));
        unsigned changed=(phase+600u)%46875u;
        for (unsigned i=0;i<changed+94;++i) {
            int32_t sample=tick(0,i>=110);
            if (i==changed+93) assert(sample==signal_at(changed,0)+(cut==end));
        }
    }
    assert(programs==before+1);
    printf("COW cut points=%u atomic one-bit change\n",end-offset+1);
    memcpy(df_image,after,DF_BYTES);
    for (unsigned pass=0;pass<2;++pass) {
        assert(boot() && engine.transport.can_redo==!!pass);
        run_ticks(200,0,false);
        run_ticks(16000,0,true);
        run_ticks(61300,0,false);
        run_ticks(1000,0,true);
        drain();
        unsigned begin=end;
        end=logbook.log.banks[0].next;
        assert(end-begin==32 && programs==before+1 && !erases);
        memcpy(after+begin,df_image+begin,32);
        for (unsigned cut=begin;cut<=end;++cut) {
            memcpy(df_image,after,cut);
            memset(df_image+cut,255,end-cut);
            bool undone=!!pass^(cut==end);
            assert(boot() && engine.transport.can_redo==undone && engine.transport.can_undo!=undone);
            unsigned changed=(phase+600u)%46875u;
            for (unsigned i=0;i<changed+94;++i) {
                int32_t sample=tick(0,i>=110);
                if (i==changed+93) assert(sample==signal_at(changed,0)+!undone);
            }
        }
    }
    printf("Undo/Redo 2 x 33 cut points, selected audio OK\n");
    memcpy(df_image,prior,DF_BYTES);
    memset(df_image+offset-8,255,8);
    assert(boot() && !pages.length);
    df_image[40960]=0;
    assert(!boot());

    continuous(4096,1000);
    PcmExtent older;
    assert(extent_at(&pages,pages.alternate,0,&older));
    fail_row=older.base.first_row;
    fail_read=2;
    assert(boot() && !fail_read && pages.unreadable==(1u<<pages.alternate));
    fail_row=0;
    run_ticks(200,0,false);
    run_ticks(16000,0,true);
    before=programs;
    unsigned selected=pages.current;
    run_ticks(61300,0,false);
    run_ticks(16000,0,true);
    drain();
    assert(pages.current==selected && pages.rejected && programs==before && !pages.underruns);
    printf("ECC retry and unavailable alternate OK\n");

    continuous(46875,1000);
    run_ticks(200,0,false);
    run_ticks(16000,0,true);
    selected=pages.current;
    unsigned df=logbook.flash.completed_programs;
    fail_read=2;
    fail_swap=true;
    run_ticks(61300,537,false);
    run_ticks(16000,0,true);
    drain();
    fail_swap=false;
    assert(!fail_read && pages.current==selected && pages.rejected==1 && !pages.underruns);
    assert(engine.transport.can_undo && logbook.flash.completed_programs==df && boot());
    assert(engine.transport.can_undo);
    printf("ECC during sounding Undo, current retained\n");
}

static void dma_tail(void)
{
    fresh();
    _Alignas(32) int32_t decoded[GROUP_FRAMES];
    DittoPcmMedia *m=&logbook.media;
    unsigned words=512u<<large;
    for (unsigned overlay=0;overlay<2;++overlay) {
        for (unsigned frames=1;frames<GROUP_FRAMES;frames+=127) {
            unsigned count=raw_pages(frames,large);
            DittoPcmEncoding fmt={0,0,frames,4*frames,DITTO_PCM_RAW32,32,
                (frames+511)/512,DITTO_PCM_CODEC_VERSION};
            DittoPcmLocator base={64,count,0,0};
            DittoPcmCowMap cow;
            assert(ditto_pcm_cow_init(&cow,&base));
            if (overlay) assert(ditto_pcm_cow_update(&cow,count-1,70,blocks));
            for (unsigned i=0;i<GROUP_FRAMES;++i) {
                decoded[i]=0x12345678;
                medium[64+i/words][i%words]=signal_at(i,0);
                if (i/words==count-1) medium[70][i%words]=signal_at(i,1);
            }
            assert(ditto_pcm_media_read(m,&base,&fmt,&cow,blocks,decoded));
            unsigned seen=reads;
            fail_read=1;
            fail_row=overlay ? 70 : 64;
            int status;
            do status=ditto_pcm_media_service(m); while(!status);
            assert(status==1 && !fail_read && reads-seen==count+1);
            for (unsigned i=0;i<frames;++i)
                assert(decoded[i]==signal_at(i,overlay && i/words==count-1));
            for (unsigned i=frames;i<GROUP_FRAMES;++i) assert(decoded[i]==0x12345678);
            ditto_pcm_media_reset(m);
        }
    }
    fail_row=0;
    printf("DMA RAW/COW tail + retry OK\n");
}

static void faults(void)
{
    fresh();
    fail_program=1;
    run_ticks(200,1,false);
    for (unsigned i=200;i<46875;++i) tick(signal_at(i,0),true);
    run_ticks(94,0,false);
    drain();
    assert(marked(pages.quarantined,1));
    assert(programs==raw_pages(46875,large)+1);
    assert(boot() && marked(pages.quarantined,1));
    unsigned normal=boot_reads;
    fail_read=1;
    assert(boot() && !fail_read && boot_reads==normal+1);
    unsigned offset=logbook.log.banks[0].next;
    static uint8_t prior[DF_BYTES],after[DF_BYTES];
    memcpy(prior,df_image,DF_BYTES);
    run_ticks(62000,0,false);
    drain();
    assert(!pages.length);
    unsigned end=logbook.log.banks[0].next;
    assert(end>offset);
    memcpy(after,df_image,DF_BYTES);
    for (unsigned cut=offset;cut<=end;++cut) {
        memcpy(df_image,prior,DF_BYTES);
        memcpy(df_image+offset,after+offset,cut-offset);
        assert(boot());
        assert(pages.length==(cut<end ? 46875u : 0u));
        if (cut==offset+11u) {
            run_ticks(62000,0,false);
            drain();
            assert(df_journal_current(&logbook.log)==1 && boot() && !pages.length);
            assert(marked(pages.owned,2) && !marked(pages.owned,42));
        }
    }
    printf("cut points=%u retries=1\n",end-offset+1);
    fresh();
    marker_row=65;
    record(46875,0);
    assert(marked(pages.quarantined,1) && !rows[1] && raw_reads==2+64*((programs+63)/64));
    verify(46875,0);
    fresh();
    rows[1]=rows[2]=64;
    medium[64][0]=1234567;
    record(46875,0);
    assert(!erases && medium[64][0]==1234567 && !marked(pages.owned,1));
    assert(boot() && marked(pages.owned,3) && !marked(pages.owned,1));
    run_ticks(62000,0,false);
    drain();
    assert(boot() && !pages.length && marked(pages.owned,3) && !marked(pages.owned,1));
    pages.block_cursor=1;
    run_ticks(20000,0,true);
    for (unsigned i=0;i<46875+94;++i) tick(signal_at(i,0),i>=110 && i<46875);
    drain();
    assert(erases==1u+(!large) && medium[64][0]==1234567);
    verify(46875,0);
    fresh();
    rows[1]=rows[2]=64;
    mark(pages.owned,1);
    mark(pages.owned,2);
    fail_erase=1;
    for (unsigned i=0;i<46875+94;++i) tick(signal_at(i,0),i>=110 && i<46875);
    drain();
    assert(erases==2 && marked(pages.quarantined,1));
    verify(46875,0);
    fresh();
    df_image[10000]=0;
    assert(paged_init_pool(&pages,&engine,(PageRegion){NULL,blocks-2},blocks,large,allowed,bad,
        (PagePort){NULL,page_start,page_poll,1000},MAX_FRAMES,46875,94));
    assert(journal_init(&logbook,&pages,1));
    assert(df_prepare(&logbook.flash,true,supply_ok,window,NULL));
    assert(journal_mount(&logbook,&engine));
    for (unsigned i=0;i<DF_SECTORS && logbook.phase!=JOURNAL_FAULT;++i)
        journal_service(&logbook,&pages,&engine,++now);
    assert(logbook.phase==JOURNAL_FAULT && !programs && !erases);
}

static void sparse(unsigned n)
{
    fresh();
    record(n,0);
    run_ticks(15500,0,true);
    unsigned start=engine.transport.phase, before=programs, changes=0;
    for (unsigned i=0;i<n;++i) {
        bool change=(((i+start)%n)%GROUP_FRAMES)==70u;
        changes+=change;
        tick(change,i>=200);
    }
    run_ticks(200,0,false);
    run_ticks(4000,0,true);
    drain();
    printf("sparse n=%u changes=%u P=%u records=%u stalls=%u\n",
        n,changes,programs-before,pages.extra_count[pages.current],pages.underruns);
    assert(programs-before==changes && !pages.underruns);
    assert(boot() && engine.transport.can_undo);
    for (unsigned g=0;g<pages.groups;++g) {
        PcmExtent x;
        assert(extent_at(&pages,pages.current,g,&x));
        if (x.fmt.frames>70u)
            assert(ditto_pcm_cow_page(&x.cow,0) || x.base.pages==1);
    }
}

static void alternating(unsigned type)
{
    unsigned n=MAX_FRAMES;
    bool varied=type!=0;
    fresh();
    if (varied) {
        for (unsigned i=0;i<n;++i) tick(signal_at(i,(i/GROUP_FRAMES)&1u ? type : 0),i>=110);
        run_ticks(94,0,true);
        drain();
        assert(!pages.underruns && programs<=raw_pages(n,large));
        if (type==3) assert(programs==raw_pages(n-(GROUP_COUNT/2)*GROUP_FRAMES,large));
        printf("mixed REC type=%u P=%u runs=%u\n",type,programs,pages.run_count[0]);
    } else record(n,0);
    run_ticks(varied ? 5000000 : 15500,0,true);
    unsigned start=engine.transport.phase, before=programs;
    for (unsigned i=0;i<n;++i) {
        unsigned g=((i+start)%n)/GROUP_FRAMES;
        tick((g&1u)!=varied ? 1900000000 : 1,i>=200);
    }
    run_ticks(200,0,false);
    run_ticks(4000,0,true);
    drain();
    assert(!pages.underruns && !pages.sum_saturations && engine.audio.wet_level_q31==INT32_MAX &&
           programs-before<=raw_pages(n,large)+1);
    assert(boot() && engine.transport.can_undo);
    printf("alternating 300s P=%u runs=%u\n",programs-before,pages.run_count[pages.current]);
    for (unsigned g=0;g<pages.groups;++g) {
        PcmExtent x;
        int32_t pcm[GROUP_FRAMES];
        assert(extent_at(&pages,pages.current,g,&x));
        DittoPcmMedia *m=&logbook.media;
        assert(ditto_pcm_media_read(m,&x.base,&x.fmt,&x.cow,blocks,pcm));
        int status;
        do status=ditto_pcm_media_service(m); while(!status);
        assert(status==1);
        for (unsigned k=0;k<x.fmt.frames;++k) {
            unsigned i=g*GROUP_FRAMES+k;
            int64_t expected=(int64_t)signal_at(i,(g&1u) ? type : 0)+
                ((g&1u)!=varied ? 1900000000 : 1);
            unsigned shift=sample_shift(x.scales,k);
            assert(llabs(decoded_pcm(pcm[k],x.scales,x.bias,x.wide_sample,k)-expected)<=(1u<<shift)-1u);
        }
        ditto_pcm_media_reset(m);
        if (varied) {
            assert(extent_at(&pages,pages.alternate,g,&x));
            assert(ditto_pcm_media_read(m,&x.base,&x.fmt,&x.cow,blocks,pcm));
            do status=ditto_pcm_media_service(m); while(!status);
            assert(status==1);
            for (unsigned k=0;k<x.fmt.frames;++k)
                assert(pcm[k]==signal_at(g*GROUP_FRAMES+k,(g&1u) ? type : 0));
            ditto_pcm_media_reset(m);
        }
    }
}

// Half an LSB at the worst shared exponent for each prior addition.
// Only legacy inputs with nonzero fractional bits can incur this error.
static bool legacy_precision;
static unsigned legacy_bound(unsigned layers)
{
    if (!legacy_precision) return 0;
    unsigned total=0;
    for (unsigned i=1;i<layers;++i) total+=1u<<(31u-__builtin_clz(i));
    return total;
}

static int32_t long_sample(unsigned i, bool loud)
{
    if (loud) return (i/GROUP_FRAMES)&1u ? 0 : signal_at(i,legacy_precision ? 0 : 1);
    unsigned type = (i/GROUP_FRAMES)%6;
    return signal_at(i,type==1 ? 2 : type==3 ? 3 : type==5 ? 7 : 0);
}

static void long_layers(bool loud)
{
    enum { N=MAX_FRAMES, PASSES=17 };
    fresh();
    for (unsigned i=0;i<N;++i) tick(long_sample(i,loud),i>=110);
    run_ticks(94,0,true);
    drain();
    unsigned maximum=0, start=programs, worst=0;
    assert(!pages.underruns && boot());
    for (unsigned pass=0;pass<PASSES;++pass) {
        run_ticks(200,0,false);
        run_ticks(15500+997*pass,0,true);
        unsigned phase=engine.transport.phase, before=programs;
        int32_t add=pass&1 ? -1 : 1;
        unsigned tolerance=legacy_bound(pass+1);
        for (unsigned i=0;i<N;++i) {
            unsigned pos=(phase+i)%N;
            assert(engine.transport.phase==pos);
            int32_t base=long_sample(pos,loud);
            int32_t out=tick(loud ? base : add,i>=200);
            int64_t ref=loud ? (int64_t)base*(pass+1u) : (int64_t)base+(pass&1);
            int64_t err=llabs(out-(int64_t)dac_ref(ref));
            if (err>worst) worst=err;
            assert(err<=tolerance);
        }
        run_ticks(200,0,false);
        run_ticks(4000,0,true);
        drain();
        unsigned runs=pages.run_count[pages.current];
        if (runs>maximum) maximum=runs;
        printf("300s layer=%u P=%u E=%u runs=%u X=%u\n",pass+1,programs-before,erases,
               runs,pages.extra_count[pages.current]);
        assert(!pages.underruns && !pages.rejected && !pages.unsaved && !pages.sum_saturations &&
               engine.audio.wet_level_q31==INT32_MAX && programs-before<=raw_pages(N,large)+4);
        if (pass+1==PASSES) {
            unsigned end=logbook.log.banks[df_journal_current(&logbook.log)].next;
            uint8_t commit[8];
            memcpy(commit,df_image+end-8,8);
            memset(df_image+end-8,255,8);
            assert(boot() && engine.transport.can_undo);
            for (unsigned i=0;i<20000;++i) {
                int32_t out=tick(0,i>=110);
                if (i<93) continue;
                int64_t ref=long_sample(i-93,loud);
                if (loud) ref*=PASSES;
                assert(llabs(out-(int64_t)dac_ref(ref))<=legacy_bound(PASSES));
            }
            assert(!pages.underruns);
            memcpy(df_image+end-8,commit,8);
        }
        assert(boot() && engine.transport.can_undo);
    }
    unsigned before=programs, erased=erases;
    for (unsigned pass=0;pass<3;++pass) {
        for (unsigned i=0;i<N+93+FADE_FRAMES;++i) {
            int32_t out=tick(0,i>=110);
            if (i<93) continue;
            int64_t ref=long_sample((i-93)%N,loud);
            ref=loud ? ref*(PASSES+(pass!=1)) : ref+(pass!=1);
            int64_t err=llabs(out-(int64_t)dac_ref(ref));
            if (err>worst) worst=err;
            assert(err<=legacy_bound(PASSES+(pass!=1)));
        }
        assert(!pages.underruns && !pages.rejected && engine.audio.wet_level_q31==INT32_MAX);
        if (pass==2) break;
        run_ticks(61300,0,false);
        run_ticks(16000,0,true);
        drain();
        assert(programs==before && erases==erased && !pages.underruns);
        assert(boot() && engine.transport.can_redo==!pass);
    }
    printf("300s REC=%u 17 DUB P=%u E=%u max_runs=%u wet=%u max_error=%u cut/Undo/Redo OK\n",
           start,before-start,erased,maximum,(PASSES+3)*N,worst);
}

static void transport_test(void)
{
    fresh();
    record(46875,0);
    run_ticks(16000,0,true);
    unsigned before=programs;
    run_ticks(200,0,false);
    run_ticks(800,0,true);
    run_ticks(200,0,false);
    run_ticks(800,0,true);
    drain();
    assert(engine.transport.mode==LOOP_STOP && programs==before && !pages.underruns);
    run_ticks(16000,0,true);
    run_ticks(200,0,false);
    run_ticks(16000,0,true);
    assert(engine.transport.mode==LOOP_PLAY && engine.transport.phase==16107);
    assert(programs==before && !pages.underruns);
    run_ticks(200,0,false);
    run_ticks(800,0,true);
    run_ticks(62000,0,false);
    drain();
    assert(engine.transport.mode==LOOP_EMPTY && !pages.length && programs==before);
    assert(boot() && engine.transport.mode==LOOP_EMPTY);
    printf("STOP RESUME CLEAR P=0 E=0\n");
}

static void rotation_test(void)
{
    fresh();
    save_pair(&pages,&engine.transport);
    pages.sent=pages.queued;
    drain();
    unsigned same=logbook.flash.completed_programs;
    save_pair(&pages,&engine.transport);
    pages.sent=pages.queued;
    drain();
    assert(same && same==logbook.flash.completed_programs && !pages.unsaved);
    fresh();
    unsigned changes=0, seq=0, erases_at_switch=0;
    int bank=0;
    while (changes<2 || logbook.flash.completed_erases<3) {
        unsigned before=logbook.flash.completed_erases;
        pages.block_cursor=(pages.block_cursor+1)%blocks;
        save_pair(&pages,&engine.transport);
        pages.sent=pages.queued;
        drain();
        int next=df_journal_current(&logbook.log);
        assert(next>=0 && logbook.log.banks[next].sequence==++seq);
        assert(logbook.flash.completed_erases-before<=1);
        if (next!=bank) {
            ++changes;
            bank=next;
            erases_at_switch=logbook.flash.completed_erases-before;
            assert(erases_at_switch==(changes==2));
            assert(boot() && df_journal_current(&logbook.log)==next);
        }
        assert(seq<11000);
    }
    assert(!programs && !erases && boot() && logbook.log.banks[bank].sequence==seq);
    printf("DFlash records=%u bank changes=%u erase at reuse=%u\n",seq,changes,erases_at_switch);

    fresh();
    for (unsigned i=0;i<512;++i) {
        pages.block_cursor=i+1;
        save_pair(&pages,&engine.transport);
        pages.sent=pages.queued;
        drain();
    }
    unsigned boundary=logbook.log.banks[0].next;
    assert(boundary==7*DF_SECTOR);
    static uint8_t committed[DF_BYTES], record[128];
    memcpy(committed,df_image,DF_BYTES);
    memcpy(df_image+boundary,df_image,DF_SECTOR);
    assert(boot() && !logbook.log.banks[0].damaged);
    ++pages.block_cursor;
    save_pair(&pages,&engine.transport);
    pages.sent=pages.queued;
    drain();
    unsigned length=logbook.log.banks[0].next-boundary;
    assert(length>24u && length<=sizeof record);
    memcpy(record,df_image+boundary,length);
    assert(logbook.flash.completed_erases==1 && boot() && logbook.log.banks[0].sequence==513);
    unsigned cuts[] = {1u,8u,16u,24u,length-1u};
    for (unsigned i=0;i<sizeof cuts/sizeof cuts[0];++i) {
        memcpy(df_image,committed,DF_BYTES);
        memcpy(df_image+boundary,record,cuts[i]);
        assert(boot() && df_journal_current(&logbook.log)==0 &&
               logbook.log.banks[0].sequence==512 && !logbook.log.banks[0].damaged);
        ++pages.block_cursor;
        save_pair(&pages,&engine.transport);
        pages.sent=pages.queued;
        drain();
        assert(logbook.flash.completed_erases==1 && boot() &&
               logbook.log.banks[0].sequence==513);
    }
    printf("DFlash sector boundary 5 torn appends: prior commit safe, 1 erase each\n");
}

static void chain_test(unsigned type)
{
    enum { N=46875, LAYERS=16 };
    static int32_t expected[N];
    fresh();
    record(N,type);
    for (unsigned i=0;i<N;++i) expected[i]=signal_at(i,type);
    unsigned initial=programs, prior=programs, previous=0;
    for (unsigned pass=0;pass<LAYERS;++pass) {
        run_ticks(15500,0,true);
        unsigned phase=engine.transport.phase;
        unsigned pos=(pass/4u)*GROUP_FRAMES+(pass%4u)*512u+90u;
        unsigned at=(pos+N-phase)%N;
        unsigned length=at<16000 ? 16000 : at+100;
        for (unsigned i=0;i<length;++i) tick(i==at ? 1 : 0,i>=200);
        run_ticks(200,0,false);
        run_ticks(2500,0,true);
        drain();
        assert(!pages.underruns && !pages.rejected && engine.transport.can_undo);
        assert(programs>prior && programs-prior<=raw_pages(GROUP_FRAMES,large));
        prior=programs;
        ++expected[pos];
        previous=pos;
    }
    for (unsigned pass=0;pass<3;++pass) {
        assert(boot() && engine.transport.can_redo==(pass==1));
        for (unsigned i=0;i<N+93+512;++i) {
            int32_t sample=tick(0,i>=110);
            unsigned pos=(i-93)%N;
            if (i>=93)
                assert(sample==expected[pos]-(pass==1 && pos==previous));
        }
        assert(!pages.underruns);
        if (pass==2) break;
        unsigned df=logbook.flash.completed_programs;
        run_ticks(61300,0,false);
        run_ticks(16000,0,true);
        drain();
        assert(!pages.underruns && logbook.flash.completed_programs-df==4 && programs==prior);
    }
    printf("chain type=%u layers=%u P=%u E=%u Undo/Redo 4 phrases each\n",
        type,LAYERS,programs-initial,erases);
}

static void live_close(void)
{
    unsigned boundary=64u*(512u<<large);
    static const int offsets[]={-1,0,1,2,511,513,1025,1537,2047,2048,2652};
    for (unsigned speed=0;speed<2;++speed) {
        read_delay=speed ? 19 : 9;
        program_delay=speed ? 100 : 75;
        for (unsigned j=0;j<sizeof offsets/sizeof offsets[0];++j) {
            unsigned n=boundary+offsets[j];
            fresh();
            for (unsigned i=0;i<2*n+93+512;++i) {
                int32_t sample=tick(signal_at(i,0),i>=110 && (i<n || i>=n+150));
                if (i>=n+93) assert(sample==signal_at((i-93-n)%n,0));
            }
            assert(!pages.underruns && !pages.failed && !pages.unsaved);
            assert(programs<=raw_pages(n,large));
        }
    }
    printf("live REC to PLAY boundary=%u 22 cases OK\n",boundary);
}

static void capacity_test(void)
{
    fresh();
    pages.run_count[0]=1;
    pages.extra_count[0]=MAX_EXTRAS;
    pages.first[0][0]=(PcmRun){0,3,64u|(32u<<21)};
    pages.extra[0][0]=(PcmExtra){0,0,3,128};
    for (unsigned i=1;i<MAX_EXTRAS;++i)
        pages.extra[0][i]=(PcmExtra){i+3,0,1,128+2*i};
    PcmExtent next={.base={192,4,0,0},.fmt={.bits=32,.mode=DITTO_PCM_RAW32}};
    static PagedLoop snapshot;
    memcpy(&snapshot,&pages,sizeof pages);
    assert(!set_extent(&pages,0,1,&next,true));
    assert(!memcmp(&snapshot,&pages,sizeof pages));
    for (unsigned i=1;i<MAX_EXTRAS;++i) pages.extra[0][i].value=128+i;
    assert(set_extent(&pages,0,1,&next,true) && pages.extra_count[0]<MAX_EXTRAS);
}

static uint64_t ns(void)
{
    struct timespec t;
    assert(!clock_gettime(CLOCK_MONOTONIC,&t));
    return (uint64_t)t.tv_sec*1000000000+t.tv_nsec;
}

static int timing_order(const void *a,const void *b)
{
    uint64_t x=*(const uint64_t *)a, y=*(const uint64_t *)b;
    return (x>y)-(x<y);
}

static void timing(void)
{
    static uint64_t times[2000];
    static uint8_t page[2048];
    volatile uint32_t touch=0;
    fresh();
    for (unsigned type=0; type<9; ++type) {
        for (unsigned i=0;i<2000;++i) {
            for (unsigned k=0;k<GROUP_FRAMES;++k)
                pages.buffer[0][k]=signal_at(i*GROUP_FRAMES+k,type);
            MediaJob job={.kind=WRITE_GROUP,.value=GROUP_FRAMES};
            uint64_t start=ns();
            assert(prepare_write(&logbook,&job));
            DittoPcmStreamWriter writer;
            assert(ditto_pcm_stream_writer_init_planned(&writer,pages.buffer[0],&logbook.plan.full));
            writer.seed_bytes=inline_seed_bytes(&logbook.plan.full);
            for (unsigned k=0;k<logbook.plan.full.pages;++k) {
                assert(ditto_pcm_stream_writer_page(&writer,page));
                touch^=page[i%2048];
            }
            times[i]=ns()-start;
        }
        qsort(times,2000,sizeof *times,timing_order);
        printf("host signal=%u p50=%llu ns p99=%llu ns\n",type,
            (unsigned long long)times[999],(unsigned long long)times[1979]);
    }
    (void)touch;
}

static void pipeline(void)
{
    static const unsigned durations[]={1,5,60,300};
    for (unsigned i=0;i<4;++i) for (unsigned k=0;k<4;++k) {
        unsigned n=durations[i]*46875u;
        fresh();
        record(n,k);
        unsigned p=programs, r=reads, df=logbook.flash.completed_programs;
        verify(n,k);
        printf("%us signal=%u P=%u E=%u raw=%u prefetch=%u boot=%u play=%u DF=%u OEM=%u\n",
            durations[i],k,p,erases,raw_reads,r,boot_reads,reads-r-boot_reads,df,(n+511)/512);
    }
}

static void profiles(void)
{
    for (unsigned maker=0; maker<256u; ++maker)
        for (unsigned id=0; id<256u; ++id)
            assert(nand_recognized(maker,id)==
                ((maker==0x2cu || maker==0xecu || maker==0xadu || maker==0x98u) &&
                 (id==0xdau || id==0xdcu)));
    uint8_t param[768];
    NandProfile oem;
    for (unsigned vendor=0; vendor<256u; ++vendor)
        for (unsigned density=0; density<256u; ++density) {
            uint8_t id[5]={(uint8_t)vendor,(uint8_t)density,0,0,0};
            bool accepted=nand_oem_profile(&oem,id);
            assert(accepted==nand_recognized(vendor,density));
            if (accepted) {
                assert(oem.blocks==(density==0xdcu ? 4096u : 2048u) &&
                       oem.page_bytes==2048u && oem.spare_bytes==64u &&
                       oem.ecc_bits==4u && oem.marker_count==2u);
                id[2]=id[3]=id[4]=0xffu;
                assert(nand_oem_profile(&oem,id) && oem.id[4]==0xffu);
            }
        }
    printf("OEM HARDWARE ID parity: manufacturer and density ONLY, 65536 pairs PASS\n");
    uint32_t factory[512]={0x7ced1770u,42}, retired[BLOCK_WORDS]={0};
    unsigned variants=sizeof nand_models/sizeof nand_models[0];
    for (unsigned i=0; i<variants; ++i) {
        const NandModel *m=&nand_models[i];
        unsigned len=m->match;
        bool onfi=m->id[0]==0x2c || m->id[0]==0xad;
        memset(param,0,sizeof param);
        memcpy(param,"ONFI",4);
        param[4]=2;
        strcpy((char *)param+44,*m->name ? m->name : "MT29F2G08");
        param[64]=m->id[0];
        NandProfile g;
        assert(nand_profile(&g,m->id,len,NULL));
        assert(model_geometry(&g));
        assert(g.blocks*(uint32_t)g.page_bytes==(m->id[1]==0xda ? 1u<<22 : 1u<<23));
        NandEvidence d={.id_bytes=len,.millivolts=3300,.retired=retired,
            .retired_words=g.blocks/32,.vendor_match=true,.features_verified=true,
            .internal_ecc_off=true,.oob_verified=true,.factory_list_only=true};
        memcpy(d.id,g.id,len);
        memcpy(d.model,g.model,20);
        if (onfi) {
            df_put32(param+80,g.page_bytes);
            df_put32(param+84,g.spare_bytes);
            df_put32(param+92,64);
            df_put32(param+96,g.blocks);
            param[100]=1; param[101]=0x23; param[102]=1; param[112]=m->ecc;
            unsigned crc=0x4f4e;
            for (unsigned j=0;j<254;++j) {
                crc^=param[j]<<8;
                for (unsigned bit=0;bit<8;++bit) crc=((crc<<1)^((crc&32768)?0x8005:0))&65535;
            }
            param[254]=crc; param[255]=crc>>8;
            memcpy(param+256,param,256);
            memcpy(param+512,param,256);
            d.parameters=param; d.parameter_bytes=sizeof param;
            assert(nand_profile(&g,m->id,len,param) && model_geometry(&g));
            memcpy(d.model,g.model,20);
        }
        assert(nand_backend(&g,&d)==(g.page_bytes==2048 ? NFC_2K : NEED_PAGE_ADAPTER));
        assert(nand_exclusions(&g,&d,factory,bad));
        assert(marked(bad,0) && marked(bad,42) && marked(bad,g.blocks/2));
        uint32_t updates[]={0x800007,0x000008,0x010009,0xff0009,0x00002a,0x04000a,UINT32_MAX};
        SavedLoop saved={.position=0x013f0020};
        assert(oem_pool(allowed,bad,g.blocks,updates,7,&saved)==g.blocks-6u);
        assert(!marked(allowed,7) && marked(allowed,9) && !marked(allowed,42) &&
            !marked(allowed,10) && !marked(allowed,g.blocks/2+32));
        d.oob_verified=false;
        assert(nand_backend(&g,&d)==NO_WRITE);
        d.oob_verified=true;
        g.spare_bytes++;
        assert(nand_backend(&g,&d)==NO_WRITE);
        if (len==8) {
            assert(!nand_model(m->id,5));
            uint8_t wrong[8];
            memcpy(wrong,m->id,8);
            wrong[7]^=1u;
            assert(!nand_profile(&g,wrong,8,NULL));
            wrong[7]^=1u;
            wrong[5]^=1u;
            assert(!nand_profile(&g,wrong,8,NULL));
        }
    }
    {
        const uint8_t same_first_five[][8] = {
            {0x98,0xda,0x90,0x15,0x76,0x14,0x03,0x00},
            {0x98,0xda,0x90,0x15,0x76,0x16,0x08,0x00}
        };
        NandProfile a,b;
        assert(!nand_profile(&a,same_first_five[0],5,NULL));
        assert(!nand_profile(&b,same_first_five[1],5,NULL));
        assert(nand_profile(&a,same_first_five[0],8,NULL));
        assert(nand_profile(&b,same_first_five[1],8,NULL));
        assert(a.page_bytes==2048u && a.spare_bytes==64u && a.ecc_bits==1u);
        assert(b.page_bytes==2048u && b.spare_bytes==128u && b.ecc_bits==8u);
        printf("TOSHIBA 5B COLLISION: 8B ID ECC1/OOB64 vs ECC8/OOB128 PASS\n");
    }
    {
        const uint8_t ids[][5] = {
            {0xec,0xda,0x80,0x15,0x50},
            {0xad,0xda,0x80,0x1d,0x00},
            {0xad,0xdc,0x10,0x95,0x54}
        };
        for (unsigned i=0; i<sizeof ids/sizeof ids[0]; ++i) {
            NandProfile g;
            assert(!nand_model(ids[i],5));
            assert(nand_profile(&g,ids[i],5,NULL) && model_geometry(&g));
            NandEvidence e={.id_bytes=5,.millivolts=3300,
                .vendor_match=true,.features_verified=true,
                .internal_ecc_off=true,.oob_verified=true,.factory_list_only=true};
            memcpy(e.id,g.id,5);
            memcpy(e.model,g.model,20);
            assert(nand_backend(&g,&e)==NFC_2K);
        }
        printf("Legacy OEM-class Samsung/Hynix 2K+64: 3 ID profiles PASS\n");
    }
    {
        uint8_t id[5]={0x2c,0xda,0x90,0x95,0x07};
        memset(param,0,sizeof param);
        memcpy(param,"ONFI",4);
        memcpy(param+44,"MT29F2G08ABAEA",15);
        param[4]=2;
        param[64]=id[0];
        df_put32(param+80,2048);
        df_put32(param+84,64);
        df_put32(param+92,64);
        df_put32(param+96,2048);
        param[100]=1;
        param[101]=0x23;
        param[102]=1;
        param[112]=4;
        unsigned crc=0x4f4e;
        for (unsigned j=0;j<254;++j) {
            crc^=param[j]<<8;
            for (unsigned bit=0;bit<8;++bit) crc=((crc<<1)^((crc&32768)?0x8005:0))&65535;
        }
        param[254]=crc;
        param[255]=crc>>8;
        memcpy(param+256,param,256);
        memcpy(param+512,param,256);
        NandProfile g;
        assert(!nand_model(id,5));
        assert(nand_profile(&g,id,5,param) && model_geometry(&g));
        NandEvidence d={.id_bytes=5,.millivolts=3300,.retired=retired,
            .retired_words=g.blocks/32,.vendor_match=true,.features_verified=true,
            .internal_ecc_off=true,.oob_verified=true,.factory_list_only=true,
            .parameters=param,.parameter_bytes=sizeof param};
        memcpy(d.id,g.id,5);
        memcpy(d.model,g.model,20);
        assert(nand_backend(&g,&d)==NFC_2K);
        const unsigned spare_cases[]={112u,128u,65u,66u,67u,63u,129u,64u};
        for (unsigned k=0;k<sizeof spare_cases/sizeof spare_cases[0];++k) {
            df_put32(param+84,spare_cases[k]);
            unsigned check=0x4f4e;
            for (unsigned i=0;i<254;++i) {
                check^=param[i]<<8;
                for (unsigned bit=0;bit<8;++bit)
                    check=((check<<1)^((check&32768)?0x8005:0))&65535;
            }
            param[254]=check;
            param[255]=check>>8;
            memcpy(param+256,param,256);
            memcpy(param+512,param,256);
            bool good=spare_cases[k]>=64u && spare_cases[k]<=128u;
            assert(nand_profile(&g,id,5,param)==good);
            if (good) {
                assert(g.spare_bytes==spare_cases[k] && model_geometry(&g));
                assert(nand_backend(&g,&d)==NFC_2K);
            }
        }
        {
            uint8_t recovered[768];
            memcpy(recovered,param,sizeof recovered);
            recovered[20]^=1u;
            recovered[256+21]^=2u;
            recovered[512+22]^=4u;
            bool crc_valid;
            for (unsigned copy=0; copy<3; ++copy) {
                assert(!parameter_matches(&g,recovered+copy*256u,&crc_valid));
                assert(!crc_valid);
            }
            onfi_majority_three(recovered);
            assert(!memcmp(recovered,param,256u));
            assert(nand_profile(&g,id,5,recovered));
            d.parameters=recovered;
            assert(nand_backend(&g,&d)==NFC_2K);
            memcpy(recovered,param,sizeof recovered);
            recovered[0]^=1u;
            recovered[256u+1u]^=2u;
            recovered[512u+2u]^=4u;
            assert(read_le32(recovered)!=0x49464e4fu);
            assert(read_le32(recovered+256u)!=0x49464e4fu);
            assert(read_le32(recovered+512u)!=0x49464e4fu);
            uint32_t a=read_le32(recovered), b=read_le32(recovered+256u);
            uint32_t c=read_le32(recovered+512u);
            assert(((a&b)|(a&c)|(b&c))==0x49464e4fu);
            onfi_majority_three(recovered);
            assert(!memcmp(recovered,param,256u));
            memcpy(recovered,param,sizeof recovered);
            for (unsigned copy=0; copy<3; ++copy)
                recovered[copy*256u+20u]^=1u;
            onfi_majority_three(recovered);
            assert(!parameter_matches(&g,recovered,&crc_valid) && !crc_valid);
            d.parameters=param;
        }
        param[80]^=1;
        param[256+80]^=1;
        param[512+80]^=1;
        assert(!nand_profile(&g,id,5,param));
        assert(nand_backend(&g,&d)==NO_WRITE);
    }
    {
        const uint8_t vendors[]={0x2c,0xec,0xad,0x98};
        for (unsigned v=0; v<4u; ++v) for (unsigned density=0; density<2u; ++density) {
            uint8_t id[5]={vendors[v],density ? 0xdc : 0xda,0x7e,0x7d,0x7c};
            memset(param,0,sizeof param);
            memcpy(param,"ONFI",4);
            param[4]=2;
            memcpy(param+44,"GENERIC-2K-ONFI",15);
            param[64]=id[0];
            df_put32(param+80,2048u);
            df_put32(param+84,v==3u ? 128u : 64u);
            df_put32(param+92,64u);
            df_put32(param+96,density ? 4096u : 2048u);
            param[100]=1;
            param[101]=0x23;
            param[102]=1;
            param[112]=v==3u ? 8u : 4u;
            uint16_t crc=0x4f4eu;
            for (unsigned i=0; i<254u; ++i) {
                crc ^= (uint16_t)param[i]<<8;
                for (unsigned j=0; j<8u; ++j)
                    crc=(crc<<1)^((crc&0x8000u) ? 0x8005u : 0u);
            }
            param[254]=(uint8_t)crc;
            param[255]=(uint8_t)(crc>>8);
            memcpy(param+256,param,256);
            memcpy(param+512,param,256);
            NandProfile g;
            assert(nand_profile(&g,id,5,param) && model_geometry(&g));
            NandEvidence d={.id_bytes=5,.millivolts=3300,.retired=retired,
                .retired_words=g.blocks/32,.vendor_match=true,.features_verified=true,
                .internal_ecc_off=true,.oob_verified=true,.factory_list_only=true,
                .parameters=param,.parameter_bytes=sizeof param};
            memcpy(d.id,g.id,5);
            memcpy(d.model,g.model,20);
            assert(nand_backend(&g,&d)==NFC_2K);
            d.oob_verified=false;
            assert(nand_backend(&g,&d)==NO_WRITE);
            d.oob_verified=true;
            g.ecc_bits=9u;
            assert(nand_backend(&g,&d)==NO_WRITE);
            param[112]=9u;
            uint16_t crc9=0x4f4eu;
            for (unsigned i=0;i<254u;++i) {
                crc9 ^= (uint16_t)param[i]<<8;
                for (unsigned bit=0;bit<8u;++bit)
                    crc9=(crc9<<1)^((crc9&0x8000u) ? 0x8005u : 0u);
            }
            param[254]=(uint8_t)crc9;
            param[255]=(uint8_t)(crc9>>8);
            memcpy(param+256,param,256);
            memcpy(param+512,param,256);
            assert(!nand_profile(&g,id,5,param));
            id[1]=0xd8;
            assert(!nand_profile(&g,id,5,param));
        }
        printf("ONFI vendor profiles: 4 vendors x DA/DC 2K PASS, unsupported vendor/density NO_WRITE\n");
    }
    {
        const uint8_t models[2][5]={{0x2c,0xdc,0x90,0x95,0x56},
                                    {0xad,0xda,0x90,0x95,0x44}};
        for (unsigned v=0;v<2u;++v) {
            memset(param,0,sizeof param);
            memcpy(param,"ONFI",4);
            param[4]=2;
            memcpy(param+44,"REVISION-ONFI-2K",16);
            param[64]=models[v][0];
            df_put32(param+80,2048u);
            df_put32(param+84,v ? 128u : 112u);
            df_put32(param+92,64u);
            df_put32(param+96,models[v][1]==0xdc ? 4096u : 2048u);
            param[100]=1;
            param[101]=0x23;
            param[102]=1;
            param[112]=8;
            uint16_t crc=0x4f4eu;
            for (unsigned i=0;i<254u;++i) {
                crc ^= (uint16_t)param[i]<<8;
                for (unsigned bit=0;bit<8u;++bit)
                    crc=(crc<<1)^((crc&0x8000u) ? 0x8005u : 0u);
            }
            param[254]=(uint8_t)crc;
            param[255]=(uint8_t)(crc>>8);
            memcpy(param+256,param,256);
            memcpy(param+512,param,256);
            NandProfile g;
            assert(nand_model(models[v],5));
            assert(nand_profile(&g,models[v],5,param) && model_geometry(&g));
            assert(g.spare_bytes==(v ? 128u : 112u) && g.ecc_bits==8u &&
                   !g.legacy && !memcmp(g.model,"REVISION-ONFI-2K",16));
            NandEvidence d={.id_bytes=5,.millivolts=3300,.retired=retired,
                .retired_words=g.blocks/32,.vendor_match=true,.features_verified=true,
                .internal_ecc_off=true,.oob_verified=true,.factory_list_only=true,
                .parameters=param,.parameter_bytes=sizeof param};
            memcpy(d.id,g.id,5);
            memcpy(d.model,g.model,20);
            assert(nand_backend(&g,&d)==NFC_2K);
            assert(nand_profile(&g,models[v],5,NULL) && g.legacy &&
                   g.spare_bytes==64u && g.ecc_bits==(v ? 1u : 4u));
            param[254]^=1;
            assert(!nand_profile(&g,models[v],5,param));
        }
        printf("Matching legacy ID + newer ONFI revisions: Micron/Hynix OOB112/128 ECC8 PASS\n");
    }
    for (unsigned v=0;v<4;++v) for (unsigned density=0;density<2;++density) {
        const uint8_t vendors[]={0x2c,0xec,0xad,0x98};
        uint8_t id[8]={vendors[v],density ? 0xdc : 0xda,0x7f,0x95,0x7f,0x7f,0x7f,0x7f};
        unsigned len=5u;
        NandProfile g;
        assert(nand_recognized(id[0],id[1]) && !nand_model(id,len));
        assert(nand_profile(&g,id,len,NULL) && model_geometry(&g));
        assert(g.page_bytes==2048u && g.spare_bytes==64u && g.legacy &&
               g.blocks==(density ? 4096u : 2048u));
        NandEvidence d={.id_bytes=len,.millivolts=3300,.retired=retired,
            .retired_words=g.blocks/32,.vendor_match=true,.features_verified=true,
            .internal_ecc_off=true,.oob_verified=true,.factory_list_only=true};
        memcpy(d.id,g.id,len);
        memcpy(d.model,g.model,20);
        assert(nand_backend(&g,&d)==NFC_2K);
        assert(nand_exclusions(&g,&d,factory,bad));
        id[3]=0x26u;
        assert(!nand_profile(&g,id,len,NULL));
        id[3]=0x7fu;
        assert(!nand_profile(&g,id,len,NULL));
        id[3]=0x05u;
        assert(!nand_profile(&g,id,len,NULL));
        id[3]=0x35u;
        assert(!nand_profile(&g,id,len,NULL));
        id[3]=0x55u;
        assert(!nand_profile(&g,id,len,NULL));
        id[3]=0x95u;
        id[1]=0xd8;
        assert(!nand_profile(&g,id,len,NULL));
    }
    for (unsigned spare=224;spare<=256;spare+=32) {
        NandProfile g={.page_bytes=4096,.spare_bytes=spare};
        assert(!virtual_pages(&pair,&g,0,2056) && !virtual_pages(&pair,&g,4096,2048));
        for (unsigned stride=2304;stride<=4096;stride+=1792) {
            assert(virtual_pages(&pair,&g,stride,2056));
            assert(2u*pair.sector==4096u+g.spare_bytes);
            assert(virtual_offset(&pair,4096)==stride+4096-pair.sector);
            int32_t src[1024],out[1024];
            for (unsigned k=0;k<1024;++k) src[k]=signal_at(k,0);
            virtual_transfer(&pair,sram,src,true);
            for (unsigned v=0;v<2;++v)
                for (unsigned k=pair.sector-60;k<pair.sector;k+=4)
                    sram[(v*stride+k)/4]=0;
            virtual_transfer(&pair,sram,out,false);
            assert(!memcmp(src,out,sizeof out));
            assert(sram[0]==UINT32_MAX && sram[512]==UINT32_MAX &&
                sram[virtual_offset(&pair,4096)/4]==UINT32_MAX);
        }
    }
    memset(bad,0,sizeof bad);
    NandProfile known_toshiba;
    assert(nand_profile(&known_toshiba,
        (uint8_t[]){0x98,0xdc,0x91,0x15,0x76},5,NULL) &&
        model_geometry(&known_toshiba) && known_toshiba.blocks==4096u &&
        known_toshiba.page_bytes==2048u && known_toshiba.spare_bytes==128u &&
        known_toshiba.ecc_bits==8u);
    assert(!nand_profile(&known_toshiba,
        (uint8_t[]){0x98,0xdc,0x90,0x15,0x76},5,NULL));
    assert(!nand_profile(&known_toshiba,
        (uint8_t[]){0x98,0xda,0x90,0x15,0x76},5,NULL));
    assert(!nand_profile(&known_toshiba,
        (uint8_t[]){0x98,0xda,0x91,0x15,0x76},5,NULL));
    assert(!nand_profile(&((NandProfile){0}),
        (uint8_t[]){0x98,0xdc,0x90,0x26,0x76},5,NULL));
    assert(!nand_recognized(0,0xdc) && !nand_recognized(0x98,0));
    assert(!nand_model((uint8_t[]){0x98,0xdc,0x90,0x26,0x76,0,0,0},8));
}

static void instant_test(unsigned delay,bool bad,bool first_ready)
{
    warm_mode=true;
    read_delay=delay;
    slow_second_block=0;
    injected_marker_row=bad ? 64u : 0u;
    fresh();
    if (first_ready) {
        unsigned ticks=0;
        while (!logbook.warm_done && ++ticks<100000u) step();
        assert(ticks<100000u && warm_status==PROBE_ERASED && !programs && !erases);
    }
    unsigned initial=raw_reads;
    record(46875u,0);
    assert(!pages.underruns && !pages.failed && !erases);
    assert(programs==92u);
    if (bad) assert(marked(pages.quarantined,1u));
    unsigned final_raw=raw_reads;
    verify(46875u,0);
    printf("INSTANT: delay=%u bad=%u initial_raw=%u P=%u E=%u final_raw=%u playback=exact\n",
           delay,bad,initial,programs,erases,final_raw);
    injected_marker_row=0;
    warm_mode=false;
}

static void dirty_calibration_test(void)
{
    warm_mode=true;
    read_delay=9;
    fresh();
    rows[1]=16;
    unsigned ticks=0;
    while (!logbook.warm_done && ++ticks<1000u) step();
    assert(ticks<1000u && logbook.warm_done &&
           !warm_calibrated && pages.warm_at==16 && raw_reads==2u);
    printf("DIRTY_CALIBRATION: raw=%u warm_at=%u calibration_skipped=1 P=%u E=%u\n",
           raw_reads,pages.warm_at,programs,erases);
    warm_mode=false;
}

static void bad_prefetch_test(void)
{
    warm_mode=true;
    read_delay=9;
    injected_marker_row=64u;
    fresh();
    unsigned ticks=0;
    while ((!logbook.warm_done || logbook.warm_block) && ++ticks<100000u) step();
    assert(ticks<100000u && marked(pages.quarantined,1u));
    assert(warm_block==2u && raw_reads==65u);
    record(46875u,0);
    assert(programs==raw_pages(46875u,false) && erases==0);
    printf("BAD_PREFETCH: skipped=1 warm_block=2 raw_reads=%u P=%u E=%u\n",
           raw_reads,programs,erases);
    injected_marker_row=0;
    warm_mode=false;
}

static void cold_test(void)
{
    warm_mode=true;
    slow_second_block=0;
    for (unsigned latency=80;latency<=640;latency*=2) {
        read_delay=latency;
        fresh();
        unsigned ticks=0;
        while ((!logbook.warm_done || logbook.warm_block) && ++ticks<100000u) step();
        assert(ticks<100000u && logbook.warm_done && !logbook.warm_block);
        unsigned initial_reads=raw_reads;
        assert(initial_reads==64u);
        unsigned expected_lead=2u*((latency+15u)/16u)+8u;
        unsigned expected_start=64u-(expected_lead>56u ? 56u : expected_lead);
        assert(pages.warm_at==expected_start);
        unsigned calibrated_at=pages.warm_at;
        record(46875u*7u,0);
        assert(pages.warm_at==calibrated_at);
        assert(!pages.underruns && !pages.failed && !erases);
        assert(programs==641u && raw_reads==704u);
        assert(boot() && engine.transport.length==46875u*7u);
        for (unsigned i=0;i<46875u;++i) tick(0,i>=110);
        assert(!pages.underruns && !pages.failed);
        printf("COLD_STRESS: delay=%u warm_at=%u idle_ticks=%u first_reads=%u total_raw=%u P=%u E=%u\n",
               latency,calibrated_at,ticks,initial_reads,raw_reads,programs,erases);
    }
    read_delay=9;
    warm_mode=false;
}

static void warm_test(void)
{
    for (unsigned latency=0; latency<3; ++latency) {
    slow_second_block=latency==0 ? 0u : latency==1 ? 24u : 48u;
    for (unsigned dirty=0; dirty<2; ++dirty) {
        unsigned programs_0=0, erases_0=0, reads_0=0;
        for (unsigned warm=0; warm<2; ++warm) {
            warm_mode=warm!=0;
            fresh();
            if (dirty) {
                rows[2]=16;
                mark(pages.owned,2);
            }
            if (dirty) {
                unsigned n=46875u*7u;
                for (unsigned i=0; i<n+94u; ++i)
                    tick(signal_at(i,0),i>=110u && i<n);
                assert(engine.transport.length==n && engine.transport.mode==LOOP_PLAY);
                drain();
                assert(programs<=raw_pages(n,large) && erases==1u);
            } else record(46875u*7u,0);
            assert(!pages.underruns && !pages.failed);
            if (!warm) {
                programs_0=programs;
                erases_0=erases;
                reads_0=raw_reads;
            } else assert(programs==programs_0 && erases==erases_0 && raw_reads==reads_0);
            printf("second_delay=%u warm=%u dirty=%u P=%u E=%u raw_reads=%u\n",
                   slow_second_block,warm,dirty,programs,erases,raw_reads);
            assert(boot() && engine.transport.length==46875u*7u);
            for (unsigned i=0; i<46875u; ++i) tick(0,i>=110);
            assert(!pages.underruns && !pages.failed);
        }
    }
    }
    slow_second_block=0;
    warm_mode=false;
}

static void warm_priority_test(void)
{
    for (unsigned claiming=0; claiming<2; ++claiming) {
        warm_mode=false;
        fresh();
        record(46875u,0);
        pages.warm_claim=warm_claim;
        pages.warm_busy=warm_busy;
        pages.pinned=false;
        reset_reader(&pages,0);
        logbook.warm_block=pages.block_cursor;
        logbook.warm_owner=logbook.alloc.block;
        logbook.warm_done=false;
        logbook.alloc.next_page=60;
        logbook.claiming=claiming;
        unsigned before_reads=reads, before_raw=raw_reads;
        step();
        assert(logbook.io==IO_READ && raw_reads==before_raw);
        step();
        assert(reads==before_reads+1u && raw_reads==before_raw &&
               logbook.io==IO_READ && !pages.underruns && !pages.failed);
        printf("WARM_PRIORITY claiming=%u urgent_PCM_READ=1 optional_RAW_READ=0 P=%u E=%u\n",
               claiming,programs,erases);
    }
}

static void bounce_test(void)
{
    Footswitch pedal;
    assert(footswitch_initialize(&pedal,46875,94,94));
    unsigned press=0, release=0, double_press=0;
    for (unsigned t=0; t<=5200; ++t) {
        bool high = t<500 || (t>=594 && t<735) ||
            (t>=2000 && t<5000 && !(t>=2094 && t<2290));
        SwitchEvent event=footswitch_sample(&pedal,t,high);
        if (event==SWITCH_PRESS) {
            assert(t==593);
            ++press;
        } else if (event==SWITCH_RELEASE) {
            assert(t==2093);
            ++release;
        } else if (event==SWITCH_DOUBLE) {
            assert(t==5093);
            ++double_press;
        } else assert(event==SWITCH_NONE);
    }
    assert(press==1 && release==1 && double_press==1);
    Footswitch hold;
    assert(footswitch_initialize(&hold,46875,94,94));
    assert(footswitch_sample(&hold,1000,false)==SWITCH_NONE);
    assert(footswitch_sample(&hold,1093,false)==SWITCH_PRESS);
    assert(footswitch_sample(&hold,1093+hold.hold_frames+1,false)==SWITCH_HOLD);
    assert(footswitch_sample(&hold,1093+hold.extended_frames+1,false)==SWITCH_EXTENDED);
    printf("FOOT_BOUNCE: press=2ms release=2ms double=300ms guard=%.2fms hold=1000ms extended=13s PASS\n",
           1000.0*pedal.bounce_frames/46875);
}

static void mode_test(void)
{
    Transport gesture = {.mode=LOOP_PLAY,.length=4096,.limit=46875};
    assert(transport_event(&gesture,SWITCH_PRESS,1000,true)==LOOP_HALT &&
           gesture.mode==LOOP_STOP);
    assert(transport_event(&gesture,SWITCH_RELEASE,2000,true)==LOOP_IDLE);
    assert(transport_event(&gesture,SWITCH_DOUBLE,3000,true)==LOOP_CLEAR &&
           gesture.mode==LOOP_EMPTY);
    gesture=(Transport){.mode=LOOP_STOP,.length=4096,.limit=46875};
    assert(transport_event(&gesture,SWITCH_PRESS,1000,true)==LOOP_RESUME &&
           gesture.mode==LOOP_PLAY);
    assert(transport_event(&gesture,SWITCH_DOUBLE,3000,true)==LOOP_CLEAR &&
           gesture.mode==LOOP_EMPTY);
    gesture=(Transport){.mode=LOOP_EMPTY,.limit=46875};
    assert(transport_event(&gesture,SWITCH_PRESS,1000,true)==LOOP_BEGIN &&
           gesture.mode==LOOP_RECORD);
    assert(transport_event(&gesture,SWITCH_RELEASE,2000,true)==LOOP_IDLE);
    assert(transport_event(&gesture,SWITCH_DOUBLE,3000,true)==LOOP_CLOSE &&
           gesture.mode==LOOP_PLAY && gesture.length==2000);
    gesture=(Transport){.mode=LOOP_EMPTY,.limit=46875};
    assert(transport_event(&gesture,SWITCH_PRESS,1000,true)==LOOP_BEGIN &&
           gesture.mode==LOOP_RECORD);
    assert(transport_event(&gesture,SWITCH_RELEASE,6000,true)==LOOP_IDLE);
    assert(transport_event(&gesture,SWITCH_DOUBLE,18000,true)==LOOP_CLOSE &&
           gesture.mode==LOOP_PLAY);
    assert(transport_event(&gesture,SWITCH_HOLD,18000+46875,true)==LOOP_CLEAR &&
           gesture.mode==LOOP_EMPTY);
    gesture=(Transport){.mode=LOOP_EMPTY,.limit=46875};
    assert(transport_event(&gesture,SWITCH_PRESS,1000,true)==LOOP_BEGIN &&
           gesture.mode==LOOP_RECORD);
    assert(transport_event(&gesture,SWITCH_HOLD,1000+46875,true)==LOOP_IDLE &&
           gesture.mode==LOOP_RECORD);
    fresh();
    assert(!pages.single_tap && engine.transport.mode==LOOP_EMPTY);
    pages.configuration_active=true;
    pages.configuration_deadline=engine.clock+46875u*3u;
    for (unsigned i=0;i<5;++i) {
        run_ticks(1500,0,false);
        run_ticks(2000,0,true);
    }
    assert(pages.single_tap && engine.transport.mode==LOOP_EMPTY);
    drain();
    assert(!programs && !erases && pages.led_pulse==3005u);
    assert(boot() && pages.single_tap && engine.transport.mode==LOOP_EMPTY);
    run_ticks(1500,0,false);
    run_ticks(18000,0,true);
    assert(engine.transport.mode==LOOP_RECORD);
    run_ticks(1500,0,false);
    run_ticks(1500,0,true);
    assert(engine.transport.mode==LOOP_PLAY);
    drain();
    run_ticks(1500,0,false);
    assert(engine.transport.mode==LOOP_STOP);
    run_ticks(16000,0,true);
    run_ticks(1500,0,false);
    assert(engine.transport.mode==LOOP_PLAY);
    run_ticks(16000,0,true);
    run_ticks(1500,0,false);
    assert(engine.transport.mode==LOOP_STOP);
    run_ticks(46875u+200u,0,false);
    assert(engine.transport.mode==LOOP_EMPTY && pages.led_pulse==2003u);
    run_ticks(1500,0,true);
    drain();
    assert(!erases);
    assert(boot() && pages.single_tap && engine.transport.mode==LOOP_EMPTY);
    pages.configuration_active=true;
    pages.configuration_deadline=engine.clock+46875u*3u;
    for (unsigned i=0;i<5;++i) {
        run_ticks(1500,0,false);
        run_ticks(2000,0,true);
    }
    drain();
    assert(!pages.single_tap && pages.led_pulse==2005u && !erases);
    assert(boot() && !pages.single_tap);
    printf("FOOT_MODES: SingleTap saved/reloaded, STOP/PLAY/CLEAR, OEM restored, NAND E=%u PASS\n",erases);
}

// Feed aligned SAI samples from two simultaneous, opposite-polarity ADCs.
// The high-gain path clips on a hard attack. Include a sustained transition,
// recovery through the threshold, silence, both rails and the low byte.
static void adc_test(void)
{
    enum { N=80000 };
    static int32_t reference[N];
    unsigned worst=0;
    for (unsigned i=0;i<N+CODEC_LATENCY;++i) {
        int32_t x=0;
        if (i==300) x=0x60000000;
        if (i==800) x=-0x60000000;
        if (i>=1200 && i<7000) x=0x0732ad00+((i%5)*256);
        if (i>=7000 && i<25000) x=-0x0732ad00;
        if (i>=25500 && i<56000) x=(signal_at(i,1)>>6)&~255;
        if (i>=56000 && i<60000) x=signal_at(i,1);
        if (i==60000) x=0x7fffff00;
        if (i==60001) x=-0x7fffff00;
        if (i<N) reference[i]=x;
        int32_t second=dac_ref((int64_t)x*10)&~255;
        int32_t y=codec_input(0u-(uint32_t)x,(uint32_t)second);
        assert(!(y&255));
        if (i<CODEC_LATENCY) { assert(!y); continue; }
        unsigned j=i-CODEC_LATENCY;
        unsigned error=(unsigned)llabs((int64_t)y-reference[j]);
        if (error>worst) worst=error;
        assert(!error);
    }
    printf("ADC aligned x10, frames=%u latency=%u max delta=%u\n",N,CODEC_LATENCY,worst);
}

static void wet_test(void)
{
    enum { N=47825, AT=12000 };
    fresh();
    record(N,4);
    run_ticks(N-engine.transport.phase,0,true);
    for (unsigned i=0;i<N;++i) {
        int32_t out=tick(i==AT ? 0x60000000 : i==0 ? 256 : 0,i>=2300);
        assert(out==0x40000000);
    }
    run_ticks(2300,0,false);
    run_ticks(16000,0,true);
    drain();
    assert(engine.transport.can_undo && engine.audio.clipped_frames==1);
    unsigned before=programs;
    const unsigned levels[]={INT32_MAX,1u<<30,0};
    for (unsigned k=0;k<3;++k) {
        assert(boot());
        uint32_t gain=levels[k];
        for (unsigned i=0;i<300;++i) {
            assert(!paged_frame(&pages,&engine,0,true,gain));
            step();
        }
        for (unsigned i=0;i<2*N+93;++i) {
            int32_t y=paged_frame(&pages,&engine,0,i>=1200,gain);
            step(); step();
            if (i<93) { assert(!y); continue; }
            unsigned pos=(i-93)%N;
            int64_t sum=INT64_C(0x40000000)+(pos==AT ? 0x60000000 : pos==0 ? 256 : 0);
            assert(y==dac_ref(k==0 ? sum : k==1 ? sum/2 : 0));
            assert(engine.audio.wet_level_q31==gain);
        }
        assert(engine.audio.clipped_frames==(k==0 ? 2u : 0u));
        assert(programs==before && !pages.underruns && !pages.rejected);
    }
    printf("WET +1.25FS isolated, +0.50FS unchanged, 3 levels x 2 passes x %u exact\n",N);
    // Interrupt the mode delta at each byte. Both takes must remain usable.
    assert(boot() && engine.transport.can_undo);
    int bank=df_journal_current(&logbook.log);
    unsigned begin=logbook.log.banks[bank].next;
    pages.configuration_active=true;
    pages.configuration_deadline=3*46875;
    for (unsigned i=0;i<5;++i) {
        run_ticks(1000,0,false);
        run_ticks(1500,0,true);
    }
    drain();
    assert(pages.led_pulse==3005 && logbook.log.banks[bank].next==begin+32);
    uint8_t delta[32];
    memcpy(delta,df_image+begin,32);
    for (unsigned cut=0;cut<=32;++cut) {
        memcpy(df_image+begin,delta,cut);
        memset(df_image+begin+cut,255,32-cut);
        assert(boot() && pages.single_tap==(cut==32) && engine.transport.can_undo);
        for (unsigned i=0;i<N+93+(cut==32 ? 1000 : 0);++i) {
            int32_t out=tick(0,i>=1000);
            unsigned start=93+(cut==32 ? 1000 : 0);
            if (i<start) assert(!out);
            else assert(out==(i-start==AT ? INT32_MAX : 0x40000000+(i==start ? 256 : 0)));
        }
        assert(!pages.underruns && programs==before && !erases);
    }
    printf("Mode save with overdub: 33 cut points, exact wet, previous take mapped\n");
}

#ifdef DITTO_INSTRUMENT_TEST
#include <math.h>
// Deterministic pluck and sustained overdub, followed by its exact inverse.
static void instrument(int hz)
{
    enum { N=46875 };
    static int32_t x[N],y[N];
    unsigned differences=0,clips=0;
    int64_t maxdiff=0;
    static float sum[N];
    for (unsigned i=0;i<N;i++) {
        double t=(double)i/N, w=t*6.283185307179586*hz;
        double pluck=exp(-4*t)*(0.6*cos(w)+0.23*cos(2*w)+0.1*cos(4*w))+
                    0.06*sin(w)+signal_at(i,0)*0x1p-31*(.008*exp(-35*t)+.0001);
        x[i]=pcm24((int32_t)llround(pluck*2147483648.));
        y[i]=pcm24((int32_t)llround(2147483648.*(.42*sin(6.283185307179586*220*t)+.15*cos(3*w)+.035*sin(w))));
        sum[i]=(float)x[i];
    }
    fresh();
    for (unsigned i=0;i<N+94;i++) tick(x[i%N],i>=1300 && i<N);
    drain();
    for (int pass=0;pass<16;pass++) {
        run_ticks(N-engine.transport.phase,0,true);
        int count=pass<8 ? pass : 16-pass;
        int sign=pass<8 ? 1 : -1;
        for (unsigned i=0;i<N;i++) {
            int32_t out=tick(sign*y[i],i>=2300);
            int64_t expected=(int64_t)x[i]+(int64_t)y[i]*count;
            assert(out==dac_ref(expected));
            clips+=out!=expected;
            sum[i]+=(float)(sign*y[i]);
            int64_t delta=llabs((int64_t)sum[i]-(expected+(int64_t)sign*y[i]));
            differences+=delta!=0;
            if (delta>maxdiff) maxdiff=delta;
        }
        run_ticks(1900,0,false);
        run_ticks(6000,0,true);
        drain();
        assert(!pages.rejected && !pages.underruns && !pages.sum_saturations && boot());
        for (unsigned i=0;i<400;++i) {
            paged_frame(&pages,&engine,0,true,1u<<28);
            step(); step();
        }
        for (unsigned i=0;i<N+93;i++) {
            int32_t out=paged_frame(&pages,&engine,0,i>=1300,1u<<28);
            step(); step();
            if (i>=93) {
                unsigned k=i-93;
                int64_t expected=(int64_t)x[k]+(int64_t)y[k]*(count+sign);
                assert(out==expected/8 && !pages.underruns);
            }
        }
        assert(!engine.audio.clipped_frames);
        run_ticks(500,0,true);
    }
    printf("pitch %d pluck/noise/sustain: %d unity + %d scaled exact, clips=%u, "
           "float32 differing sums=%u peak delta=%lld\n",
           hz,N*16,N*16,clips,differences,(long long)maxdiff);
}
#endif

static void direct_hold_test(unsigned n)
{
    fresh();
    record(n,1);
    if (engine.transport.mode==LOOP_STOP) {
        run_ticks(16000,0,true);
        run_ticks(1200,0,false);
    }
    run_ticks(16000,0,true);
    // A real first overdub, with a second transient well away from its start.
    unsigned start=engine.transport.phase;
    for (unsigned i=0;i<16800;++i) tick(i==601 ? 256 : 0,i>=1100);
    run_ticks(1300,0,false);
    run_ticks(17000,0,true);
    drain();
    assert(engine.transport.can_undo && !pages.unsaved);
    for (unsigned path=0;path<3;++path) {
        if (path==1) {
            run_ticks(1100,0,false);
            run_ticks(1600,0,true);
            run_ticks(1200,0,false);
            run_ticks(16000,0,true);
            assert(engine.transport.mode==LOOP_STOP);
        }
        if (path==2) assert(boot());
        if (path) { run_ticks(1300,0,false); run_ticks(16000,0,true); }
        assert(engine.transport.mode==LOOP_PLAY);
        unsigned current=pages.current, prior=pages.alternate;
        run_ticks(1500,512,false);
        run_ticks(16500,512,true);
        assert(engine.transport.mode==LOOP_DUB);
        run_ticks(46875,0,false);
        assert(engine.transport.pending_dub);
        run_ticks(1,0,false);
        run_ticks(15000,0,true);
        drain();
        assert(engine.transport.mode==LOOP_PLAY && engine.transport.length==n);
        assert(!pages.pending && !engine.transport.pending_dub && engine.transport.can_undo &&
               !engine.transport.can_redo && pages.current==current && pages.alternate==prior);
        assert(pages.led_pulse==340);
        for (unsigned i=0;i<n;++i) {
            unsigned pos=engine.transport.phase;
            int32_t got=tick(0,true);
            assert(got==dac_ref((int64_t)signal_at(pos,1)+(pos==(start+601)%n ? 256 : 0)));
        }
        assert(!pages.underruns && !pages.rejected && !pages.unsaved);
    }
    assert(boot() && engine.transport.can_undo && engine.transport.length==n);
    printf("DUB HOLD n=%u previous pair exact live/STOP/boot\n",n);
}

static void short_on_long(unsigned n)
{
    const unsigned take=5*46875;
    fresh();
    record(n,1);
    run_ticks(16000,0,true);
    // Cross both group zero and the wrap, with a partial first and last group.
    run_ticks(n-take/2-engine.transport.phase,0,true);
    unsigned start=engine.transport.phase;
    for (unsigned i=0;i<take;++i) tick((i&1) ? 0x10000000 : -0x10000000,i>=1700);
    run_ticks(1600,0,false);
    run_ticks(18000,0,true);
    drain();
    assert(!pages.underruns && !pages.rejected && !pages.unsaved && engine.transport.can_undo);
    unsigned before=programs, erased=erases;
    for (unsigned k=0;k<3;++k) {
        assert(boot() && engine.transport.mode==LOOP_STOP && engine.transport.length==n);
        assert(engine.transport.can_redo==(k==1));
        for (unsigned i=0;i<n+93;++i) {
            int32_t got=tick(0,i>=1200);
            if (i<93) { assert(!got); continue; }
            unsigned pos=i-93, d=(pos+n-start)%n;
            int64_t want=signal_at(pos,1);
            if (k!=1 && d<take) want+=(d&1) ? 0x10000000 : -0x10000000;
            assert(got==dac_ref(want));
        }
        if (k!=2) {
            run_ticks(47000,0,false);
            run_ticks(16000,0,true);
            drain();
        }
        assert(!pages.underruns && !pages.rejected && !pages.unsaved);
        assert(programs==before && erases==erased);
    }
    printf("5s DUB across seam n=%u committed/undo/redo after boot exact. Silent holds P/E=0/0\n",n);
}

static void edge_test(void)
{
    // Both the synthetic one-frame limit and the shortest debounced pair.
    fresh();
    engine.transport.limit=1;
    for (unsigned i=0;i<1200;++i) {
        int32_t y=tick(i==0 ? 123456 : 0,i>=600);
        assert(y==(i>=94 ? 123456 : 0));
    }
    drain();
    assert(boot() && engine.transport.length==1);
    fresh();
    record(938,1);
    verify(938,1);
    fresh();
    run_ticks(14*46875,0,false);
    assert(engine.transport.mode==LOOP_EMPTY && engine.extended_events==1 &&
           pages.led_pulse==1000 && !pages.length);
    LevelControl l={0};
    for (unsigned i=0;i<63;++i) { level_update(&l,16); assert(!startup_minimum(&l)); }
    level_update(&l,16);
    assert(startup_minimum(&l));
    level_update(&l,80);
    assert(!startup_minimum(&l) && l.value==17);
    fresh();
    record(46875,1);
    assert(boot());
    unsigned before=programs;
    for (unsigned pass=0;pass<2;++pass) {
        pages.configuration_active=true;
        pages.configuration_deadline=engine.clock+3*46875;
        for (unsigned i=0;i<4;++i) {
            run_ticks(40,0,false); run_ticks(30,0,true);
            run_ticks(1200,0,false); run_ticks(30,0,true);
            run_ticks(30,0,false); run_ticks(1800,0,true);
        }
        run_ticks(pages.configuration_deadline-engine.clock-1300,0,true);
        run_ticks(1300-(pass ? 94 : 93),0,false);
        run_ticks(1700,0,true);
        drain();
        assert(pages.single_tap==!!pass && !pages.configuration_active && !pages.ignore_until_release);
        assert(!engine.pedal.repeat_allowed && engine.transport.mode==LOOP_STOP && programs==before);
        assert(boot() && pages.single_tap==!!pass && engine.transport.length==46875);
    }
    // A release which started just before HOLD must remain a short tap.
    run_ticks(46874,0,false);
    assert(engine.transport.mode==LOOP_PLAY);
    run_ticks(16000,0,true);
    assert(engine.transport.mode==LOOP_PLAY);
    run_ticks(1100,0,false);
    run_ticks(1500,0,true);
    assert(boot() && engine.transport.mode==LOOP_STOP);
    for (unsigned i=0;i<46875;++i) tick(0,false);
    assert(!tick(0,true) && engine.transport.mode==LOOP_EMPTY && pages.led_pulse==2003);
    run_ticks(1800,0,true);
    drain();
    assert(programs==before && !erases && boot() && pages.single_tap && !pages.length);
    run_ticks(14*46875,0,false);
    assert(engine.transport.mode==LOOP_RECORD);
    printf("Boot ADC, 5 taps boundary/bounce, saved mode/loop, 999.98ms vs 1s, silent CLEAR, stuck PASS\n");
}

static void delayed_hold_test(void)
{
    fresh();
    record(4096,1);
    assert(boot());
    unsigned before=programs;
    run_ticks(1000,0,false);
    run_ticks(15000,0,true);
    assert(engine.transport.press_mode==LOOP_STOP);
    pages.resetting_maps=true;
    run_ticks(47000,0,false);
    pages.resetting_maps=false;
    run_ticks(16000,0,true);
    assert(!pages.retry_event && engine.transport.mode==LOOP_PLAY);
    // Inject backpressure after a real DUB. Its deferred HOLD must survive
    // release without committing the take before queue space returns.
    run_ticks(1000,256,false);
    run_ticks(16000,256,true);
    run_ticks(46875,0,false);
    assert(engine.transport.pending_dub && pages.queued==pages.done);
    pages.done-=JOB_COUNT;
    for (unsigned i=0;i<500;++i) paged_frame(&pages,&engine,0,i!=0,INT32_MAX);
    assert(pages.retry_event && !pages.commit_deferred && !engine.transport.can_undo);
    pages.done+=JOB_COUNT;
    run_ticks(2000,0,true);
    drain();
    assert(!pages.pending && !engine.transport.can_undo && !pages.retry_event);
    assert(boot() && engine.transport.length==4096);
    pages.single_tap=true;
    pages.readonly=true;
    run_ticks(47000,0,false);
    run_ticks(2000,0,true);
    assert(engine.transport.mode==LOOP_PLAY && pages.length);
    assert(programs==before && !erases);
    printf("Deferred DUB, HOLD under queue pressure, refused CLEAR preserve loop PASS\n");
}

static void powercut_dub_test(void)
{
    const unsigned cuts[]={0,511,2048,8192,20500};
    for (unsigned i=0; i<sizeof cuts/sizeof *cuts; ++i) {
        fresh();
        record(46875,0);
        run_ticks(15500,0,true);
        unsigned programs_before=programs;
        unsigned df_before=logbook.flash.completed_programs;
        run_ticks(200,0,false);
        assert(engine.transport.mode==LOOP_DUB);
        run_ticks(250,0,true);
        run_ticks(cuts[i],1,true);
        assert(engine.transport.mode==LOOP_DUB &&
               logbook.flash.completed_programs==df_before && !pages.failed);
        unsigned partial_programs=programs-programs_before;
        verify(46875,0);
        assert(engine.transport.mode==LOOP_PLAY && !pages.underruns && !pages.failed);
        printf("DUB_POWERCUT: cut=%u new_programs=%u recovered_original=1 E=%u\n",
               cuts[i],partial_programs,erases);
    }
}

int main(int argc,char **argv)
{
    setbuf(stdout,NULL);
    profiles();
    medium=calloc(MAX_BLOCKS*64,sizeof *medium);
    assert(medium);
    if (argc>2) {
        large=!strcmp(argv[2],"4k");
        blocks=!strcmp(argv[2],"dc") ? MAX_BLOCKS : NAND_BLOCKS;
    }
    if (argc>1 && strcmp(argv[1],"stage")==0) {
        adc_test();
        wet_test();
#ifdef DITTO_INSTRUMENT_TEST
        instrument(41);
        instrument(330);
#endif
        direct_hold_test(4096);
        direct_hold_test(4097);
        direct_hold_test(47825);
        edge_test();
        delayed_hold_test();
        short_on_long(41*46875);
        short_on_long(MAX_FRAMES);
    }
    else if (argc>1 && strcmp(argv[1],"dubboundary")==0) {
        const unsigned lengths[]={4096u,4097u,8191u,8192u,8193u};
        for (unsigned i=0; i<sizeof lengths/sizeof lengths[0]; ++i) {
            dub(lengths[i],0);
            dub(lengths[i],1);
        }
    }
    else if (argc>1 && strcmp(argv[1],"wearnoise")==0) {
        const unsigned lengths[]={34345u,46875u};
        const int32_t layers[]={1000,1500000000};
        for (unsigned a=0;a<2;++a) for (unsigned b=0;b<2;++b) {
            unsigned n=lengths[a];
            int32_t layer=layers[b];
            fresh();
            record(n,0);
            unsigned recorded=programs;
            if (engine.transport.mode==LOOP_STOP) {
                run_ticks(15500,0,true);
                run_ticks(200,0,false);
            }
            run_ticks(15500,0,true);
            assert(engine.transport.mode==LOOP_PLAY);
            unsigned start=engine.transport.phase;
            unsigned length=n+n/3u;
            run_ticks(200,layer,false);
            run_ticks(length-200u,layer,true);
            run_ticks(200,0,false);
            run_ticks(n+1000u,0,true);
            drain();
            assert(engine.transport.mode==LOOP_PLAY && engine.transport.can_undo);
            unsigned record_limit=raw_pages(n,large);
            unsigned dub_limit=record_limit+raw_pages(n/3u,large);
            assert(!pages.underruns && !pages.rejected && !erases &&
                   recorded<=record_limit && programs-recorded<=dub_limit);
            for (unsigned g=0;g<pages.groups;++g) {
                PcmExtent x;
                int32_t pcm[GROUP_FRAMES];
                assert(extent_at(&pages,pages.current,g,&x));
                DittoPcmMedia *m=&logbook.media;
                assert(ditto_pcm_media_read(m,&x.base,&x.fmt,&x.cow,blocks,pcm));
                int status;
                do status=ditto_pcm_media_service(m); while(!status);
                assert(status==1);
                for (unsigned k=0;k<x.fmt.frames;++k) {
                    unsigned i=g*GROUP_FRAMES+k;
                    unsigned repeats=length/n+((i+n-start)%n<length%n);
                    int64_t expected=(int64_t)signal_at(i,0)+(int64_t)layer*repeats;
                    int64_t actual=decoded_pcm(pcm[k],x.scales,x.bias,x.wide_sample,k);
                    assert(llabs(actual-expected)<=(int64_t)repeats*((1u<<sample_shift(x.scales,k))-1u));
                }
                ditto_pcm_media_reset(m);
            }
            printf("WEAR_NOISE N=%u layer=%d record=%u/%u DUB=%u/%u total=%u E=%u\n",
                   n,layer,recorded,record_limit,programs-recorded,dub_limit,programs,erases);
        }
    }
    else if (argc>1 && strcmp(argv[1],"wearbudget")==0) {
        unsigned n=argc>2 ? (unsigned)strtoul(argv[2],NULL,10) : 34345u;
        assert(n==34345u || n==46875u);
        const unsigned layers[]={1000u,1500000000u};
        for (unsigned i=0;i<sizeof layers/sizeof layers[0];++i) {
            continuous(n,layers[i]);
            unsigned ceiling=(n==34345u ? 121u : 163u)+2u*i;
            assert(!erases && programs<=ceiling);
            printf("WEAR_BUDGET samples=%u layer=%u total_PROGRAM=%u limit=%u ERASE=%u raw_single_pass=%u\n",
                   n,layers[i],programs,ceiling,erases,(n+511u)/512u);
        }
    }
    else if (argc>1 && strcmp(argv[1],"powercutdub")==0) powercut_dub_test();
    else if (argc>1 && strcmp(argv[1],"bounce")==0) bounce_test();
    else if (argc>1 && strcmp(argv[1],"modes")==0) mode_test();
    else if (argc>1 && strcmp(argv[1],"warmprio")==0) warm_priority_test();
    else if (argc>1 && strcmp(argv[1],"dirtycal")==0) dirty_calibration_test();
    else if (argc>2 && (!strcmp(argv[1],"instant") || !strcmp(argv[1],"instantready")))
        instant_test((unsigned)atoi(argv[2]),argc>3 && atoi(argv[3])!=0,
                     !strcmp(argv[1],"instantready"));
    else if (argc>1 && strcmp(argv[1],"badwarm")==0) bad_prefetch_test();
    else if (argc>1 && strcmp(argv[1],"cold")==0) cold_test();
    else if (argc>1 && strcmp(argv[1],"warm")==0) warm_test();
    else if (argc>1 && strcmp(argv[1],"profiles")==0) {}
    else if (argc>1 && strcmp(argv[1],"all")==0) pipeline();
    else if (argc>1 && strcmp(argv[1],"audio")==0) audio_test();
    else if (argc>1 && strcmp(argv[1],"hold")==0) sounding_hold();
    else if (argc>1 && strcmp(argv[1],"headroom")==0) headroom();
    else if (argc>1 && strcmp(argv[1],"rotation")==0) rotation_test();
    else if (argc>1 && strcmp(argv[1],"live")==0) live_close();
    else if (argc>1 && strcmp(argv[1],"chain")==0) {
        chain_test(0);
        chain_test(2);
    }
    else if (argc>1 && strcmp(argv[1],"timing")==0) timing();
    else if (argc>1 && strcmp(argv[1],"faults")==0) {
        dma_tail();
        faults();
        recovery_test();
        transport_test();
        capacity_test();
    }
    else if (argc>1 && strcmp(argv[1],"sparse")==0) sparse(MAX_FRAMES-1000);
    else if (argc>1 && strcmp(argv[1],"alternating")==0) alternating(0);
    else if (argc>1 && strcmp(argv[1],"fragment")==0) {
        alternating(2);
        alternating(3);
        alternating(7);
        alternating(8);
    }
    else if (argc>1 && strcmp(argv[1],"long")==0) long_layers(false);
    else if (argc>1 && strcmp(argv[1],"loud")==0) long_layers(true);
    else if (argc>1 && strcmp(argv[1],"legacy")==0) {
        legacy_precision=true;
        long_layers(true);
    }
    else if (argc>1 && strcmp(argv[1],"multi")==0) {
        unsigned lengths[]={46875,234375,20481,4096,4097,8200,6144};
        for (unsigned i=0;i<sizeof lengths/sizeof lengths[0];++i) {
            continuous(lengths[i],1000);
            continuous(lengths[i],1500000000);
        }
    }
    else if (argc>1 && strcmp(argv[1],"dub")==0) {
        dub(46875,0);
        dub(46875,1);
        dub(46875,INT32_MIN);
        dub(46875*5,1);
    }
    else {
        unsigned n=argc>1 ? strtoul(argv[1],NULL,10) : 46875;
        for (unsigned type=0;type<9;++type) {
            fresh();
            record(n,type);
            verify(n,type);
            printf("frames=%u type=%u P=%u R=%u E=%u\n",n,type,programs,reads,erases);
        }
    }
    free(medium);
}
