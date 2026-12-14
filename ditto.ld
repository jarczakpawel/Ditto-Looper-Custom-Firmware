ENTRY(ditto_entry)
MEMORY {
    APP (rx) : ORIGIN = 0x4000, LENGTH = 368K
    RAM (rwx) : ORIGIN = 0x1fff0000, LENGTH = 128K
}
PHDRS {
    application PT_LOAD FLAGS(5);
    vectors PT_LOAD FLAGS(4);
    runtime PT_LOAD FLAGS(7);
    zero PT_LOAD FLAGS(6);
}
SECTIONS {
    .entry : { KEEP(*(.entry)) } > APP :application
    .text : { *(.text*) *(.rodata*) . = ALIGN(4); } > APP :application
    .vectors ORIGIN(RAM) : {
        _vectors = .;
        KEEP(*(.vectors))
        _vectors_end = .;
    } > RAM AT> APP :vectors
    _vectors_image = LOADADDR(.vectors);
    .data : {
        _data = .;
        *(.ramcode*) *(.data*)
        . = ALIGN(4);
        _data_end = .;
    } > RAM AT> APP :runtime
    _data_image = LOADADDR(.data);
    _app_end = _data_image + SIZEOF(.data);
    _app_packets = (_app_end - ORIGIN(APP) + 127) / 128;
    _app_sector_end = (_app_end + 4095) & ~4095;
    .bss (NOLOAD) : {
        . = ALIGN(512);
        _bss = .;
        _bdt = .; *(.bdt) _bdt_end = .;
        . = ALIGN(32);
        _pcm = .; *(.pcm)
        _pcm_end = .;
        *(.bss*) *(COMMON)
        . = ALIGN(8);
        _bss_end = .;
    } > RAM :zero
    _stack = ORIGIN(RAM) + LENGTH(RAM) - 8;
    /DISCARD/ : { *(.ARM.exidx*) *(.ARM.extab*) *(.comment*) }
}
ASSERT(ADDR(.entry) == 0x4000 && ditto_entry == 0x4001, "Boot handoff")
ASSERT(SIZEOF(.vectors) == 1024, "Vector length")
ASSERT(_bss_end + 8192 <= _stack, "Stack reserve")
ASSERT(ORIGIN(APP) == 0x4000 && ORIGIN(APP) + LENGTH(APP) == 0x60000, "OEM application range")
ASSERT(_vectors_image == ADDR(.text) + SIZEOF(.text) && _data_image == _vectors_image + SIZEOF(.vectors), "Contiguous load image")
ASSERT(_app_packets > 0 && _app_packets <= 0xb80 && _app_sector_end <= 0x60000, "OEM update range")
ASSERT((_vectors & 1023) == 0, "VTOR alignment")
ASSERT((_bdt & 511) == 0 && _bdt_end - _bdt == 512, "USB BDT")
ASSERT((_pcm & 31) == 0 && _pcm + 4096 <= 0x20000000, "PCM DMA bank")
