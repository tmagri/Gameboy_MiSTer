# SGB built-in SFX bank (full 73-effect bank)

This folder holds the tooling and generated assets for the **Super Game Boy
BIOS's built-in sound-effect bank** playback (the SGB `SOUND` packet command,
$41), ported from the `chromatic_fpga_sgb_oc` project and tailored for this
MiSTer core:

- chromatic's playback engine was trimmed to the 7 effects Kirby Dream Land 2
  needs because its FPGA had no room. The MiSTer Cyclone V has plenty, so this
  port plays the **full bank: all 73 effects** (SFX-A `A01..A30` = 48 effects,
  SFX-B `B01..B19` = 25 effects).
- The effects are stored **BRR-compressed** (SNES audio format, ~1 MB total)
  and streamed from the core's SDRAM (unused channel 2, bank `2'b10`), decoded
  on the fly by `rtl/sgb_sfx_play.v`.

The effects were rendered by executing the real SGB BIOS APU code
(N-SPC driver) in a cycle-accurate SPC700 emulator feeding a faithful
SNES DSP emulation (an [ares](https://github.com/ares-emulator/ares) port).
See the `sgb_sfx` folder of `chromatic_fpga_sgb_oc` for the renderer
(`render.py`, needs your own `SGB1.sfc` dump) and the rendered `wav/` sources.

## Files

| File | Purpose |
|---|---|
| `build_bank.py` | Bank builder (BRR encoder + packer). Contains the AUTHORITATIVE decode reference `dec_sample` — the RTL player must match it bit-exactly. |
| `bank/sgb_sfx_bank.bin` | The full bank, 1,034,016 bytes. Copy to your SD card and load via OSD `Load SGB SFX bank` (visible when Super Game Boy mode is On). |
| `bank/sgb_sfx_bank.vh` | Generated manifest (count / table offset / bank size). |
| `bank/sgb_sfx_bank.json` | Generated per-effect manifest (record, offset, bytes, loop, samples). |

`rtl/sgb_sfx_bank.vh` is the copy the RTL includes; after regenerating, copy
`bank/sgb_sfx_bank.vh` over it.

## Bank format

```
[ BRR streams, each 16-byte aligned ][ index table ]
```

Index table record (16 bytes, little-endian), one per effect, in
`A01..A30, B01..B19` order:

```
u32 offset        byte offset of the BRR stream within the bank
u32 length        BRR byte count (multiple of 9)
u32 loop_offset   byte offset (within the stream) of the loop-start block,
                  0xFFFFFFFF = one-shot
u32 sample_count  decoded sample count (informational)
```

SGB `SOUND` packet mapping (full bank): SFX-A number `n` (byte 1, 1..48)
plays record `n-1`; SFX-B number `m` (byte 2, 1..25) plays record `47+m`.
Bit 7 of a SFX byte requests a stop of the currently playing effect.

## Regenerating the bank

```sh
# wav/ = the 73 rendered effects from chromatic_fpga_sgb_oc (or re-render
# them there with render.py + your SGB1.sfc)
python3 build_bank.py --wav <path-to>/wav --out bank
cp bank/sgb_sfx_bank.vh ../rtl/sgb_sfx_bank.vh
```

Note `build_bank.py` carries a `FORCE_FULL_LOOP = {'b0b'}` override: B0B
(Wave) sustains on the real SGB until a stop packet, but the renderer's
capture holds only one pass, so its loop point is forced to byte 0. The
bank shipped here was built with that override active.
