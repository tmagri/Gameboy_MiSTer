#!/usr/bin/env python3
"""Sample-exact checker for the SGB SFX playback testbenches.

Re-decodes the bank with a pure-python copy of the ares/SNES-DSP BRR decode
(the same `dec_sample` math build_bank.py encoded against) and compares
bit-exactly with the captures tb_sgb_sfx_play.v wrote to sim/sgb_sfx/out/:

  fx000.raw .. fx072.raw  full playback of every record
                          (one-shots to natural end; looping records across
                           the loop jump: samples + 256 samples)
  fx100.raw  A02 first 500 samples (retrigger test, segment 1)
  fx101.raw  B01 first 500 samples after retrigger (segment 2)
  fx102.raw  B01 first 300 samples (stop mid-play)
  fx103.raw  A01 full play after stop-in-fetch recovery
  fx104.raw  B01 first 200 samples (run_en drop)
  fx105.raw  A03 full play after corrupt-record attempts
  fx106.raw  B01 first 100 samples (reset mid-play)

Optionally (--wav DIR) correlates the decoded A-effects against the source
WAVs they were BRR-encoded from (sanity floor: >= 0.90; BRR is lossy).

Exit code 0 only if every capture matches bit-exactly.
"""
import json
import os
import struct
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "out")
BANK_DIR = os.path.normpath(os.path.join(HERE, "..", "..", "SGB_SFX", "bank"))
BANK_BIN = os.path.join(BANK_DIR, "sgb_sfx_bank.bin")
BANK_JSON = os.path.join(BANK_DIR, "sgb_sfx_bank.json")


def dec_sample(nib, shift, filt, p1, p2):
    """Bit-exact ares/SNES-DSP BRR sample decode (half-scale state space)."""
    if shift <= 12:
        t = (nib << shift) >> 1
    else:
        t = -2048 if nib < 0 else 0
    if filt == 1:
        f = (p1 >> 1) + ((-p1) >> 5)
    elif filt == 2:
        p2h = p2 >> 1
        f = p1 - p2h + (p2h >> 4) + ((p1 * -3) >> 6)
    elif filt == 3:
        p2h = p2 >> 1
        f = p1 - p2h + ((p1 * -13) >> 7) + ((p2h * 3) >> 4)
    else:
        f = 0
    acc = t + f
    acc = max(-32768, min(32767, acc))
    out = (acc << 1) & 0xFFFF
    return out - 65536 if out >= 32768 else out


def render(bank, offset, length, loop, nsamples):
    """Decode BRR blocks exactly like sgb_sfx_play.v does.

    high-nibble-first; history persists across blocks and loop jumps; at an
    end block, jump to `loop` when the block's loop bit is set and the table
    loop is valid, else stop.
    """
    out = []
    pos = offset
    end_pos = offset + length
    p1 = p2 = 0
    while len(out) < nsamples:
        if pos + 9 > end_pos:
            break  # defensive; a valid bank never runs off the end
        hdr = bank[pos]
        sh = hdr >> 4
        fl = (hdr >> 2) & 3
        lp = (hdr >> 1) & 1
        en = hdr & 1
        for j in range(8):
            b = bank[pos + 1 + j]
            for nib in (b >> 4, b & 15):  # HIGH nibble first
                s = nib - 16 if nib >= 8 else nib
                o = dec_sample(s, sh, fl, p1, p2)
                out.append(o)
                p2, p1 = p1, o
        pos += 9
        if en:
            if lp and loop is not None:
                pos = offset + loop
            else:
                break
    return out[:nsamples]


def read_raw(path):
    data = open(path, "rb").read()
    if len(data) % 2:
        raise ValueError(f"{path}: odd byte count")
    return list(struct.unpack(f"<{len(data)//2}h", data))


def compare(name, got, want):
    if len(got) != len(want):
        print(f"FAIL {name}: length {len(got)} != expected {len(want)}")
        return False
    for k, (g, w) in enumerate(zip(got, want)):
        if g != w:
            print(f"FAIL {name}: first mismatch at sample {k}: "
                  f"got {g} want {w}")
            return False
    print(f"ok   {name}: {len(got)} samples bit-exact")
    return True


def wav_corr(a, b):
    n = min(len(a), len(b))
    if n == 0:
        return 0.0
    # subsample long effects to keep this fast
    step = max(1, n // 40000)
    ia = a[0:n:step]
    ib = b[0:n:step]
    dot = sum(x * y for x, y in zip(ia, ib))
    na = sum(x * x for x in ia) ** 0.5
    nb = sum(y * y for y in ib) ** 0.5
    return dot / (na * nb) if na > 0 and nb > 0 else 0.0


def main():
    wav_dir = None
    if "--wav" in sys.argv:
        wav_dir = sys.argv[sys.argv.index("--wav") + 1]

    bank = open(BANK_BIN, "rb").read()
    meta = json.load(open(BANK_JSON))
    recs = [None] * 73
    for name, info in meta.items():
        recs[info["record"]] = (name, info)
    assert all(r is not None for r in recs)

    ok = True

    # ---- full playback of all 73 records ------------------------------------
    for i in range(73):
        name, info = recs[i]
        nblocks = info["bytes"] // 9
        if info["loop_offset"] is None:
            want_len = nblocks * 16          # one-shot: plays to the end block
        else:
            want_len = info["samples"] + 256  # loop: capture crosses the jump
        want = render(bank, info["offset"], info["bytes"],
                      info["loop_offset"], want_len)
        got = read_raw(os.path.join(OUT, f"fx{i:03d}.raw"))
        ok &= compare(f"fx{i:03d} ({name})", got, want)

    # ---- special-case captures ------------------------------------------------
    _, a02 = recs[1]
    _, a01 = recs[0]
    _, a03 = recs[2]
    _, b01 = recs[48]
    specs = [
        (100, a02, 500),
        (101, b01, 500),
        (102, b01, 300),
        (103, a01, None),   # full one-shot
        (104, b01, 200),
        (105, a03, None),
        (106, b01, 100),
    ]
    for num, info, n in specs:
        if n is None:
            n = (info["bytes"] // 9) * 16
        want = render(bank, info["offset"], info["bytes"],
                      info["loop_offset"], n)
        got = read_raw(os.path.join(OUT, f"fx{num:03d}.raw"))
        ok &= compare(f"fx{num:03d} ({info['record']:02d} first {n})", got, want)

    # ---- optional WAV correlation ---------------------------------------------
    if wav_dir:
        import wave
        for i in range(48):
            name, info = recs[i]
            path = os.path.join(wav_dir, name)
            if not os.path.exists(path):
                print(f"note {name}: wav not found, skipped")
                continue
            with wave.open(path, "rb") as wf:
                assert wf.getsampwidth() == 2 and wf.getnchannels() == 1
                raw = wf.readframes(wf.getnframes())
            wav_smp = list(struct.unpack(f"<{len(raw)//2}h", raw))
            dec_smp = render(bank, info["offset"], info["bytes"], None,
                             len(wav_smp))
            c = wav_corr(dec_smp, wav_smp)
            status = "ok  " if c >= 0.90 else "FAIL"
            if c < 0.90:
                ok = False
            print(f"{status} {name}: wav correlation {c:.4f}")

    print("CHECKER PASS" if ok else "CHECKER FAIL")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
