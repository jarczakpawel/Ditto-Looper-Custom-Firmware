# Ditto Looper Custom Firmware

<table>
<tr>
<td width="160" valign="top"><img src="docs/assets/ditto-looper.jpg" width="145" alt="TC Electronic Ditto Looper"></td>
<td valign="top">
<p>Open-source firmware for the iconic <strong>TC Electronic Ditto Looper from 2013</strong>. It's a small, great pedal that, in my opinion, deserves a second life.</p>
<p>I personally use Ditto exclusively to record single loops, without overdubs. The original footswitch operation wasn't very convenient for me, and that's where the idea of creating my own firmware came from. Along the way, I also became incredibly interested in programming the <strong>Kinetis K20</strong> microcontroller and working with NAND memory.</p>
</td>
</tr>
</table>

The firmware offers two operating modes: **Single-Track Loop**, which was the main inspiration for the project, and **Overdub (OEM)**, which preserves the classic Ditto controls.

If you notice anything that could be improved, I warmly encourage you to submit **Issues**, share your experiences, and contribute to the firmware.

I'd be truly delighted if other enthusiasts were interested in working together on software not only for Ditto but also for other older guitar effects pedals.

**It's worth dusting off pedals that still have enormous potential!**

**[Technical documentation: compilation, USB-MIDI and memory](docs/TECHNICAL.md)**

## What has changed:

| OEM                                                                    | **Custom Firmware** | |
|------------------------------------------------------------------------| --- | --- |
| GPIO filtering. Footswitch response delay: **approximately 11 ms**. | Improved switch debouncing. Delay reduced to **approximately 2 ms**. | **5 times faster footswitch response.** |
| Recording starts after footswitch filtering, with a delay of approximately **11 ms**. | **Precise REC synchronization** with the moment of pressing. Compensation for switch and audio codec latency. | **Approximately 11 ms less offset at the beginning of a recording** relative to the actual press. |
| **32-bit summation** with saturation (`QADD`) during overdubbing. | **40-bit summation** with additional headroom and scaling before limiting the output signal. | **256 times more summation headroom (+48 dB)** - allows more loud overdubs to be layered without premature clipping, preserving dynamics, detail and clarity of sound. |
| Volume control with truncation of the fractional part during calculations. | **Q31 with round-to-nearest-even** and multiplication bypassed at full volume. | Smaller rounding errors, greater mixing precision and fewer calculations. |
| **144-sample fade-out and fade-in** during state changes. | **144-sample crossfade** between loop versions during UNDO/REDO and a **3 ms fade-out on STOP**, eliminating abrupt signal cutoff. | Smoother overdub switching and fewer audible clicks. |
| Knob adjustment based on a window of ADC samples.                          | **Moving sum of 64 readings** and limiting gain changes between samples. | Lower CPU load and smoother Loop Level adjustment. |
| **2048 PCM32 samples = 4 NAND pages** of 2 KiB each.                        | **Lossless SIGNED24 / ALIGNED24: 3 pages**, when the data allows it. | **25% fewer PCM pages written** in that case. |
| Uncompressed sample storage.                                         | **Automatic selection of RAW32, 24-bit, DELTA0/1/2 or CONSTANT** for each group. | Less data in NAND without losing input sample values. |
| Overdubs written sequentially in full **2 KiB NAND pages**. | **Copy-on-write (COW)** - writing only modified pages of a PCM group. | In a suitable case, **1 write instead of 4** - less NAND wear. |
| Playback banks of 512 samples.                                       | **4096 samples cached in RAM**, groups of 2048 and read-ahead. | The first **87.4 ms** of a loop is available in RAM; short loops do not need to read NAND continuously. |
| Audio reads from several queues. NAND erase operations can take priority over some audio reads. | **Prioritized PCM reads** - audio data is fetched before background work, with obsolete requests skipped. | **Lower risk of playback interruptions** during intensive NAND activity. |
| NAND read via DMA into an intermediate buffer, followed by copying or mixing samples by the CPU. | **Direct DMA reading into the PCM buffer** for RAW32 pages, when memory and alignment allow it. | **Less copying in RAM and lower CPU load** during playback. |
| Factory track and metadata system, with UNDO/REDO support. | **Three independent recording maps** - current, previous and prepared overdub - and a transactional DFlash journal. | **Safe overdub commits.** |
| Factory UNDO/REDO mechanism based on track states. | **DUB + HOLD** cancels only the current, uncommitted overdub and preserves the previous UNDO/REDO pair. | Previously committed overdubs remain available. |
| Detection of factory-bad NAND blocks and marking blocks after erase failures. | **Retiring NAND blocks from use** after program or erase failures, with this state remembered; after a program failure, an attempt to write again to another block. | Faulty blocks are skipped on subsequent writes. |

## Modes and footswitch gestures

### Gestures in Single-Track Loop mode:

| State | Gesture | Action | LED |
| --- | --- | --- | --- |
| EMPTY | PRESS | Starts REC immediately. | Red |
| REC | PRESS | Immediately ends REC and starts PLAY. | Green |
| REC | PRESS-HOLD | Switches to PLAY and after 1 s: CLEAR. | Green, then 3 red flashes |
| PLAY | PRESS | Immediate STOP, the recording remains. | Off |
| STOP | PRESS | PLAY from the beginning. | Green |
| PLAY | PRESS-HOLD | Switches to STOP and after 1 s: CLEAR. | 3 red flashes |
| STOP | PRESS-HOLD | Switches to PLAY and after 1 s: CLEAR. | 3 red flashes |
| PLAY / STOP | Double-click | The first PRESS changes PLAY/STOP, the second immediately performs CLEAR. (faster CLEAR) | 3 red flashes |

### Gestures in Overdub (OEM) mode:

| State | Gesture | Action | LED |
| --- | --- | --- | --- |
| EMPTY | PRESS | Starts REC. | Red |
| EMPTY | PRESS-HOLD | Starts REC and after 1 s: CLEAR. | Red, then turns off |
| REC | PRESS | Ends REC and starts PLAY. | Green |
| REC | Double-click | Ends REC and switches to STOP. | Flashing green |
| PLAY | PRESS | Starts DUB. | Red |
| DUB | PRESS | Ends DUB and switches to PLAY; releasing the footswitch commits the overdub. | Green |
| PLAY / DUB | Double-click | The second PRESS switches to STOP. | Flashing green |
| STOP | PRESS | PLAY from the beginning. | Green |
| PLAY | PRESS-HOLD | Starts DUB and after 1 s performs UNDO / REDO, if available. | Green |
| DUB | PRESS-HOLD | Ends DUB and after 1 s cancels that overdub. | Green |
| STOP | PRESS-HOLD | Resumes PLAY and after 1 s: CLEAR. | Off after CLEAR |
| PLAY / DUB | Double-click + HOLD on second PRESS | The second PRESS switches to STOP, after 1 s: CLEAR. | Off after CLEAR |

## How to switch modes?

1. Insert a **JACK plug into INPUT**.
2. Turn **LOOP LEVEL (Volume) all the way down**.
3. Connect the **9 V power supply without holding the footswitch**.
4. Within the first **3 seconds** after startup, perform **5 complete quick clicks**: PRESS + RELEASE.
5. 🟢 **5 green flashes** = **Single-Track Loop**. 🔴 **5 red flashes** = **Overdub (OEM)**. The mode is remembered;

## How to flash the firmware?

1. Insert a **JACK plug into the INPUT jack**.
2. Connect **USB to the computer**.
3. Press and hold the **footswitch**.
4. While holding down the footswitch, connect the **9 V power supply**.
5. Use the flashing tool from the **Releases** section on this page.
