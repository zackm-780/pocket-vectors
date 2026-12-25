#!/usr/bin/env python3
"""Generate the radio voice clips (A8, A9) with CMU Flite.

    python3 tools/audio/make_radio_clips.py [--voice tower] [--out assets/audio/radio] [--wav DIR]
    python3 tools/audio/make_radio_clips.py --selftest

Needs the `flite` program (2.2; Debian / Ubuntu: apt install flite) and Python 3.10 or later.
tools/audio/radio_words.txt is the word list; one file per voice comes out, in the format of
tools/audio/README.md (8 kHz mono G.711 mu-law with an index). The same input gives the same bytes.

Each word is spoken in the middle of a short carrier sentence and cut out at the segment
boundaries Flite reports, so it has the melody and length of running speech. It is then
band-limited (300 Hz - 3.4 kHz), resampled to 8 kHz, lifted a little around 2.2 kHz, trimmed,
levelled to -16 dBFS RMS with a soft limiter at -1 dBFS and faded at both ends.

Flite and its voices are Copyright Carnegie Mellon University and the University of Edinburgh,
under a BSD-style licence (see port/licenses/); the clips are produced with them.
"""
from __future__ import annotations

import argparse
import array
import math
import operator
import re
import shutil
import struct
import subprocess
import sys
import tempfile
import wave
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from typing import NamedTuple

HERE = Path(__file__).resolve().parent
WORDS_PATH = HERE / "radio_words.txt"
OUT_PATH = HERE.parents[1] / "assets/audio/radio"

RATE_HZ = 8000
MAGIC = b"PVRADIO1"
KEY_BYTES = 24
ENTRY_FORMAT = f"<{KEY_BYTES}sIHH"
FLAG_GROUPS = 1
PLAYER_VOICE = "pilot1"  # the one voice of the player: the only one with the [player] words
MAX_TOTAL_BYTES = 3_000_000

PASS_HZ = 3400.0       # the resampler is flat to here ...
STOP_HZ = 4000.0       # ... and stopped from here (half the output rate)
STOP_DB = 60.0
HIGHPASS_HZ = 300.0
PRESENCE_HZ = 2200.0
PRESENCE_DB = 3.0
PRESENCE_Q = 0.7
TARGET_RMS_DB = -16.0  # over the active frames
KNEE = 0.55            # the limiter works above this (full scale = 1)
CEILING = 29052        # largest sample written: the mu-law level under -1 dBFS
TRIM_DB = -40.0        # silence: this far under the loudest 5 ms
TRIM_PAD_S = 0.004
HISS_GAIN = 1.5        # "+hiss": how strong the copy of the sibilants is ...
HISS_SHIFT_HZ = 2500.0 # ... and how far down it is moved
FADE_S = 0.004
EDGE_S = 0.003         # digital silence at both ends, so that joins never click


class Voice(NamedTuple):
    flite: str       # Flite voice
    speed: float     # played at this speed: below 1 is a lower, bigger speaker
    stretch: float   # tempo wanted, as Flite's duration_stretch (smaller is faster)
    carrier: str     # the carrier sentence this voice is clearest with


# Voice 0 is the tower, 1..3 are pilots; the file names go by role, so a voice can be swapped here.
VOICES = {
    "tower": Voice("slt", 0.92, 0.85, "at"),   # a woman, so no pilot or GPWS warning sounds like it
    "pilot1": Voice("awb", 1.00, 0.90, "go"),  # Scottish
    "pilot2": Voice("rms", 0.90, 0.85, "see"),  # a deeper man
    "pilot3": Voice("rms", 1.10, 0.85, "see"),  # a lighter man
}

# Carrier sentences: (words before, their phones, words after, their phones). "alone" is the word by
# itself. A line of radio_words.txt may name one for its word with "@name".
CARRIERS = {
    "at": ("at", "ae t", "today", "t ax d ey"),
    "go": ("go", "g ow", "on", "aa n"),
    "see": ("see", "s iy", "now", "n aw"),
    "my": ("my", "m ay", "eye", "ay"),
    "alone": ("", "", "", ""),
}


class Word(NamedTuple):
    key: str
    say: str      # what Flite is given; [..] is one word in phones
    carrier: str  # "" for the voice's own
    hiss: bool    # copy the sibilants down into the band
    voice: str    # "" or the one voice this line is for
    tower: bool
    pilot: bool
    player: bool  # of PLAYER_VOICE alone
    groups: bool


def read_words(path: Path = WORDS_PATH) -> list[Word]:
    words: list[Word] = []
    tower = pilot = player = groups = False
    for number, line in enumerate(path.read_text(encoding="ascii").splitlines(), 1):
        line = line.split("#", 1)[0].strip()
        if not line:
            continue
        where = f"{path.name}:{number}"
        if line.startswith("["):
            tags = line.strip("[]").split()
            if not tags or tags[0] not in ("both", "tower", "pilot", "player"):
                raise SystemExit(f"{where}: unknown section {line}")
            tower, pilot = tags[0] in ("both", "tower"), tags[0] in ("both", "pilot")
            player = tags[0] == "player"
            groups = "groups" in tags[1:]
            continue
        voice = ""
        if line.startswith("@"):  # a fix for one voice
            voice, _, line = line[1:].partition(" ")
            if voice not in VOICES:
                raise SystemExit(f"{where}: unknown voice {voice}")
        elif not (tower or pilot or player):
            raise SystemExit(f"{where}: a word before the first section")
        hiss = " +hiss" in line
        line, _, carrier = (part.strip() for part in line.replace(" +hiss", "").partition("@"))
        key, _, say = (part.strip() for part in line.partition("="))
        if carrier and carrier not in CARRIERS:
            raise SystemExit(f"{where}: unknown carrier {carrier}")
        if key != key.upper() or not key:
            raise SystemExit(f"{where}: key {key!r} is not upper case")
        if len(key) >= KEY_BYTES:
            raise SystemExit(f"{where}: key {key!r} is longer than {KEY_BYTES - 1} characters")
        words.append(Word(key, say or key.lower(), carrier, hiss, voice, tower, pilot, player,
                          groups))
    for name in VOICES:
        keys = [w.key for w in words_for(name, words)]
        twice = sorted({k for k in keys if keys.count(k) > 1})
        if twice:
            raise SystemExit(f"{path.name}: twice in {name}: {', '.join(twice)}")
    for fix in (w for w in words if w.voice):
        if fix.key not in (w.key for w in words_for(fix.voice, words)):
            raise SystemExit(f"{path.name}: {fix.voice} has a fix for {fix.key}, which it hasn't")
    return words


def words_for(name: str, words: list[Word]) -> list[Word]:
    """The words of one voice, with that voice's own fixes in place."""
    fixes = {w.key: w for w in words if w.voice == name}
    result = []
    for word in words:
        said = word.tower if name == "tower" else word.pilot
        if word.voice or not (said or (word.player and name == PLAYER_VOICE)):
            continue
        fix = fixes.get(word.key)
        if fix:
            word = word._replace(say=fix.say, carrier=fix.carrier, hiss=fix.hiss)
        result.append(word)
    return result


# ---- Flite --------------------------------------------------------------------------------------

def speak(say: str, carrier: str, voice: Voice, folder: Path) -> tuple[array.array, int]:
    """The samples of `say`, cut out of its carrier sentence, and their rate."""
    before, beforePhones, after, afterPhones = CARRIERS[carrier]
    # Phones go in through a lexicon addendum under made-up head words.
    lexicon, forced = [], []

    def headword(match: re.Match) -> str:
        head = f"zo{'bdfgmn'[len(lexicon)]}ak"
        lexicon.append(f"{head} : {match.group(1)}")
        forced.append(match.group(1).split())
        return head

    text = " ".join(p for p in (before, re.sub(r"\[([^\]]*)\]", headword, say), after) if p)
    wav, lex = folder / "w.wav", folder / "lex.txt"
    command = ["flite", "-voice", voice.flite, "--setf",
               f"duration_stretch={voice.stretch * voice.speed:.4f}"]
    if lexicon:
        lex.write_text("\n".join(lexicon) + "\n", encoding="ascii")
        command += ["-add_lex", str(lex)]
    command += ["-t", text, "-psdur", "-o", str(wav)]
    run = subprocess.run(command, check=True, capture_output=True, text=True)
    segments = [(name, float(end)) for name, end in
                (item.rsplit(":", 1) for item in run.stdout.split())]
    with wave.open(str(wav), "rb") as w:
        rate = w.getframerate()
        samples = array.array("h", w.readframes(w.getnframes()))
    if sys.byteorder == "big":
        samples.byteswap()

    spoken = [i for i, (name, _) in enumerate(segments) if name != "pau"]
    head, tail = beforePhones.split(), afterPhones.split()
    names = [segments[i][0] for i in spoken]
    inner = spoken[len(head):len(spoken) - len(tail)]
    if names[:len(head)] != head or names[len(names) - len(tail):] != tail or not inner:
        raise SystemExit(f"flite said {text!r} unexpectedly: {' '.join(names)}")
    said = " " + " ".join(segments[i][0] for i in inner) + " "
    for phones in forced:
        if " " + " ".join(p.rstrip("01") for p in phones) + " " not in said:
            raise SystemExit(f"flite did not take the phones of {say!r}: {said.strip()}")
    # The diphone voices start their audio in the middle of the leading pause.
    shiftS = -segments[0][1] / 2 if voice.flite.startswith("kal") else 0.0
    first, last = inner[0], inner[-1]
    start = segments[first - 1][1] if first > 0 else 0.0
    begin = max(0, round((start + shiftS) * rate))
    end = min(len(samples), round((segments[last][1] + shiftS) * rate))
    return samples[begin:end], rate


# ---- signal processing --------------------------------------------------------------------------

def bessel_i0(x: float) -> float:
    total = term = 1.0
    k = 0
    while term > 1e-12 * total:
        k += 1
        term *= (x / (2 * k)) ** 2
        total += term
    return total


def hiss(x: list[float], rateHz: int) -> list[float]:
    """Adds a copy of the sibilants moved down into the radio's band. An "s" lies mostly above
    3.4 kHz, so that without this a voice's "six" can lose both of them."""
    frame = int(0.005 * rateHz)
    powers = frame_powers(x, frame)
    upper = frame_powers(highpass(highpass(x, 3000.0, rateHz), 3000.0, rateHz), frame)
    floor = max(powers) * 1e-4
    sibilant = [p > floor and u > 0.5 * p for p, u in zip(powers, upper)]
    high = highpass(highpass(x, 3800.0, rateHz), 3800.0, rateHz)
    out, amount = [], 0.0
    for n, v in enumerate(x):
        amount += (sibilant[n // frame] - amount) * 0.05
        carrier = 2 * math.cos(2 * math.pi * HISS_SHIFT_HZ * n / rateHz)
        out.append(v + amount * HISS_GAIN * high[n] * carrier)
    return out


def resample(x: list[float], inRateHz: float, outRateHz: float) -> list[float]:
    """Kaiser-windowed sinc: low pass and rate change in one."""
    step = inRateHz / outRateHz
    cutoff = (PASS_HZ + STOP_HZ) / 2 / inRateHz  # cycles per input sample
    width = (STOP_HZ - PASS_HZ) / inRateHz
    taps = math.ceil((STOP_DB - 7.95) / (2.285 * 2 * math.pi * width))
    half = taps // 2 + 1
    beta = 0.1102 * (STOP_DB - 8.7)
    i0 = bessel_i0(beta)
    kernels: dict[int, list[float]] = {}

    def kernel(phase: int) -> list[float]:
        frac = phase / 1000
        h = []
        for k in range(-half + 1, half + 1):
            t = k - frac
            sinc = 2 * cutoff if t == 0 else math.sin(2 * math.pi * cutoff * t) / (math.pi * t)
            r = t / half
            h.append(sinc * bessel_i0(beta * math.sqrt(max(0.0, 1 - r * r))) / i0)
        gain = sum(h)
        return [v / gain for v in h]

    padded = [0.0] * half + x + [0.0] * (half + 2)
    out = []
    for n in range(int(len(x) / step)):
        at = round(n * step * 1000)
        j, phase = at // 1000, at % 1000
        h = kernels.get(phase)
        if h is None:
            h = kernels[phase] = kernel(phase)
        out.append(sum(map(operator.mul, h, padded[j + 1:j + 1 + len(h)])))
    return out


def biquad(x: list[float], b0: float, b1: float, b2: float, a1: float, a2: float) -> list[float]:
    out, x1, x2, y1, y2 = [], 0.0, 0.0, 0.0, 0.0
    for v in x:
        y = b0 * v + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2
        out.append(y)
        x1, x2, y1, y2 = v, x1, y, y1
    return out


def highpass(x: list[float], cutHz: float, rateHz: int = RATE_HZ) -> list[float]:
    w = 2 * math.pi * cutHz / rateHz
    alpha, c = math.sin(w) / math.sqrt(2), math.cos(w)
    a0 = 1 + alpha
    return biquad(x, (1 + c) / 2 / a0, -(1 + c) / a0, (1 + c) / 2 / a0, -2 * c / a0,
                  (1 - alpha) / a0)


def peaking(x: list[float], centreHz: float, gainDb: float, q: float) -> list[float]:
    w = 2 * math.pi * centreHz / RATE_HZ
    alpha, c, a = math.sin(w) / (2 * q), math.cos(w), 10 ** (gainDb / 40)
    a0 = 1 + alpha / a
    return biquad(x, (1 + alpha * a) / a0, -2 * c / a0, (1 - alpha * a) / a0, -2 * c / a0,
                  (1 - alpha / a) / a0)


def frame_powers(x: list[float], frame: int) -> list[float]:
    return [sum(v * v for v in x[i:i + frame]) / len(x[i:i + frame])
            for i in range(0, len(x), frame)]


def trim(x: list[float]) -> list[float]:
    frame = int(0.002 * RATE_HZ)
    powers = frame_powers(x, frame)
    floor = max(powers) * 10 ** (TRIM_DB / 10)
    loud = [i for i, p in enumerate(powers) if p > floor]
    pad = int(TRIM_PAD_S * RATE_HZ)
    return x[max(0, loud[0] * frame - pad):min(len(x), (loud[-1] + 1) * frame + pad)]


def active_rms(x: list[float]) -> float:
    """RMS over the 20 ms frames that are within 30 dB of the loudest one."""
    powers = frame_powers(x, int(0.020 * RATE_HZ))
    floor = max(powers) * 1e-3
    active = [p for p in powers if p > floor]
    return math.sqrt(sum(active) / len(active))


def limit(v: float) -> float:
    a = abs(v)
    if a <= KNEE:
        return v
    room = CEILING / 32768 - KNEE
    return math.copysign(KNEE + room * math.tanh((a - KNEE) / room), v)


def level(x: list[float]) -> list[float]:
    target = 10 ** (TARGET_RMS_DB / 20)
    gain = target / active_rms(x)
    for _ in range(4):  # the limiter takes a little away again
        y = [limit(v * gain) for v in x]
        gain *= target / active_rms(y)
    return y


def fade(x: list[float]) -> list[float]:
    n = min(int(FADE_S * RATE_HZ), len(x) // 2)
    for i in range(n):
        g = 0.5 - 0.5 * math.cos(math.pi * i / n)
        x[i] *= g
        x[-1 - i] *= g
    edge = [0.0] * int(EDGE_S * RATE_HZ)
    return edge + x + edge


def process(samples: array.array, rateHz: int, speed: float, sibilants: bool) -> list[int]:
    """Flite's samples to the clip's: 16-bit values at 8 kHz."""
    x = [v / 32768 for v in samples]
    if sibilants:
        x = hiss(x, rateHz)
    x = resample(x, rateHz * speed, RATE_HZ)
    x = highpass(x, HIGHPASS_HZ)
    x = peaking(x, PRESENCE_HZ, PRESENCE_DB, PRESENCE_Q)
    x = fade(level(trim(x)))
    return [max(-CEILING, min(CEILING, round(v * 32768))) for v in x]


# ---- G.711 mu-law -------------------------------------------------------------------------------

BIAS = 0x84
CLIP = 32635


def mulaw_encode(sample: int) -> int:
    sign = 0x80 if sample < 0 else 0
    magnitude = min(abs(sample), CLIP) + BIAS
    exponent = magnitude.bit_length() - 8
    mantissa = (magnitude >> (exponent + 3)) & 0x0F
    return ~(sign | (exponent << 4) | mantissa) & 0xFF


def mulaw_decode(code: int) -> int:
    code = ~code & 0xFF
    exponent, mantissa = (code >> 4) & 7, code & 0x0F
    magnitude = (((mantissa << 3) + BIAS) << exponent) - BIAS
    return -magnitude if code & 0x80 else magnitude


def selftest() -> int:
    levels = sorted({mulaw_decode(c) for c in range(256)})
    errors = 0
    previous = -40000
    for sample in range(-32768, 32768):
        code = mulaw_encode(sample)
        back = mulaw_decode(code)
        clipped = max(-CLIP, min(CLIP, sample))
        step = 8 << (((~code & 0xFF) >> 4) & 7)
        # Within half a step of the input (the top one also takes the clipped rest), and never
        # falling as the input rises.
        errors += abs(back - clipped) > step // 2 + (4 if abs(sample) > 32124 else 0)
        errors += back < previous
        previous = back
    for code in range(256):  # every code comes back, but for minus zero
        errors += mulaw_encode(mulaw_decode(code)) != (0xFF if code == 0x7F else code)
    errors += (mulaw_decode(0x00), mulaw_decode(0x80), mulaw_decode(0xFF)) != (-32124, 32124, 0)
    errors += len(levels) != 255 or CEILING not in levels
    print(f"mu-law: 65536 inputs and 256 codes checked, {errors} errors")
    return 1 if errors else 0


# ---- files --------------------------------------------------------------------------------------

def make_clip(job: tuple[Word, Voice]) -> list[int]:
    word, voice = job
    with tempfile.TemporaryDirectory() as folder:
        samples, rate = speak(word.say, word.carrier or voice.carrier, voice, Path(folder))
    return process(samples, rate, voice.speed, word.hiss)


def make_clips(words: list[Word], voice: Voice) -> list[list[int]]:
    with ProcessPoolExecutor() as pool:
        return list(pool.map(make_clip, [(word, voice) for word in words], chunksize=4))


def bin_bytes(words: list[Word], clips: list[list[int]]) -> bytes:
    index, data = bytearray(), bytearray()
    for word, clip in sorted(zip(words, clips), key=lambda pair: pair[0].key.encode("ascii")):
        if not 1 <= len(clip) <= 0xFFFF:
            raise SystemExit(f"{word.key}: {len(clip)} samples don't fit the index")
        index += struct.pack(ENTRY_FORMAT, word.key.encode("ascii"), len(data), len(clip),
                             FLAG_GROUPS if word.groups else 0)
        data += bytes(mulaw_encode(v) for v in clip)
    return MAGIC + struct.pack("<II", len(words), RATE_HZ) + bytes(index) + bytes(data)


def write_wav(path: Path, clip: list[int]) -> None:
    """The clip as it will be heard: after mu-law, 16-bit, 8 kHz."""
    samples = array.array("h", (mulaw_decode(mulaw_encode(v)) for v in clip))
    if sys.byteorder == "big":
        samples.byteswap()
    with wave.open(str(path), "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(RATE_HZ)
        w.writeframes(samples.tobytes())


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--voice", choices=list(VOICES), help="make this one only")
    ap.add_argument("--out", type=Path, default=OUT_PATH, help="folder of the .bin files")
    ap.add_argument("--wav", type=Path, help="also write every clip as DIR/<voice>/<KEY>.wav")
    ap.add_argument("--words", type=Path, default=WORDS_PATH, help="word list")
    ap.add_argument("--selftest", action="store_true", help="check the mu-law coder and stop")
    args = ap.parse_args()
    if args.selftest:
        return selftest()
    if not shutil.which("flite"):
        print("make_radio_clips: flite not found (apt install flite)", file=sys.stderr)
        return 2
    words = read_words(args.words)
    args.out.mkdir(parents=True, exist_ok=True)
    for name, voice in VOICES.items():
        if args.voice not in (None, name):
            continue
        mine = words_for(name, words)
        clips = make_clips(mine, voice)
        data = bin_bytes(mine, clips)
        (args.out / f"{name}.bin").write_bytes(data)
        if args.wav:
            (args.wav / name).mkdir(parents=True, exist_ok=True)
            for word, clip in zip(mine, clips):
                write_wav(args.wav / name / f"{word.key.replace(' ', '_')}.wav", clip)
        seconds = sum(map(len, clips)) / RATE_HZ
        print(f"{name + '.bin':11s} {len(mine):4d} clips  {seconds:6.1f} s  "
              f"{len(data) / 1024:7.1f} KiB  (flite {voice.flite} x{voice.speed:.2f}, "
              f"stretch {voice.stretch:.2f})")
    total = sum(p.stat().st_size for p in (args.out / f"{n}.bin" for n in VOICES) if p.exists())
    print(f"total {total / 1024:.0f} KiB ({total} bytes) in {args.out}")
    if total > MAX_TOTAL_BYTES:
        print(f"make_radio_clips: over the limit of {MAX_TOTAL_BYTES} bytes", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
