# Technical documentation

[Back to README](../README.md)

## Compilation

Required: Clang and LLD.

```bash
clang --target=arm-none-eabi -mcpu=cortex-m4 -mthumb -std=gnu11 -O3 -ffreestanding -fno-builtin -fno-strict-aliasing -ffunction-sections -fdata-sections -nostdlib -fuse-ld=lld -Wl,--gc-sections -Wl,-T,ditto.ld ditto_k20.c -o ditto_custom.elf
```

## USB-MIDI and flashing

The original OEM bootloader remains unchanged. Ditto uses USB-MIDI.

| USB VID:PID | Mode |
| --- | --- |
| `1220:0025` | `Ditto Boot` - bootloader |
| `1220:0026` | `Ditto Looper` - application |

To enter the bootloader: connect USB, hold down the footswitch and, while still holding it, connect the 9 V power supply. A JACK plug should be inserted into the INPUT jack.

OEM SysEx update protocol:

- Prefix: `F0 00 20 1F 00 75`.
- Start: `51 01`; data: `52 00`; end: `52 01` (all wrapped in SysEx and terminated with `F7`).
- A data packet contains **the packet number, total number of packets and 128 bytes of the application**, encoded into the 7-bit MIDI format.
- The bootloader writes only to the application area `0x04000-0x5FFFF`. The sender must maintain intervals between packets. Acknowledgment of every packet by the bootloader is not assumed.


## USB-MIDI diagnostics

Text commands are sent via SysEx with the prefix `F0 00 20 1F 00 75 15`, using 7-bit encoding. The response has the same prefix and begins with `OK`.

**OEM** - examples of commands available in the original firmware:

| Command | Purpose |
| --- | --- |
| `getswver 1`, `getswver 2` | Version and build number |
| `getpotvals` | Potentiometer readings |
| `serialget` | Serial number |
| `readaddress` | Read the specified memory address |
| `getbadblockentries`, `getfactorybadblockentries` | Information about faulty NAND blocks |
| `getblockerasecounts`, `getblockwritecounts` | NAND block operation counters |
| `getnandflashtestresult` | NAND diagnostic result |

**Custom Firmware** retains the OEM commands and extends diagnostics with:

| Command | Purpose |
| --- | --- |
| `getlooperstats` | Loop state, phase, error counters |
| `getstage` | Queue, read and journal state |
| `getnandinfo`, `getnandwear` | NAND model/parameters and operation counters |
| `getflashlayout` | Internal Flash parameters |
| `readflashblock` | Read a PFlash block to verify firmware |
| `enterbootloader` | Enter the bootloader after arming and confirmation |
| `resetirqmax` | Reset the maximum interrupt duration counter |

## Memory map

**Kinetis K20 - internal PFlash (512 KiB, physical addresses):**

| Addresses | Size | Purpose |
| --- | ---: | --- |
| `0x00000-0x03FFF` | 16 KiB | Original OEM bootloader - do not overwrite |
| `0x04000-0x5FFFF` | 368 KiB | Application - the only area updated by the bootloader |
| `0x60000-0x7BFFF` | 112 KiB | OEM data/service area - not updated |
| `0x7C000-0x7FFFF` | 16 KiB | OEM settings/system area - not updated |

PFlash has **4 KiB** erase sectors. `ditto.ld` restricts the image to the application area.

| Memory | Addresses / organization | Purpose |
| --- | --- | --- |
| SRAM | `0x1FFF0000-0x2000FFFF`, 128 KiB | Code executed from RAM, audio buffers, DMA, state |
| DFlash / FlexNVM | `0x10000000-0x1007FFFF`, 512 KiB, 4 KiB sectors, programming in 8 B units | Custom Firmware change journal and metadata (when the memory is correctly configured) |
| External NAND | 2048 B pages + 64 B OOB, 64 pages per block | PCM recordings, loop maps, UNDO/REDO |

The Custom Firmware journal uses two DFlash banks of 256 KiB each. State and audio in NAND have separate storage formats.

## NAND chips recognized by OEM

| Manufacturer ID | Manufacturer |
| --- | --- |
| `2C` | Micron |
| `EC` | Samsung |
| `AD` | Hynix / SK hynix |
| `98` | Toshiba |

OEM accepts codes `DA` (**2 Gbit, 2048 blocks**) and `DC` (**4 Gbit, 4096 blocks**) for each of these manufacturers, assuming a geometry of 2 KiB data + 64 B OOB and 64 pages/block (128 KiB data/block).

This is the **OEM recognition rule**, not confirmation that all specific memory models and revisions have been physically tested. My unit has Micron memory `2C DA 90 95 06`.
