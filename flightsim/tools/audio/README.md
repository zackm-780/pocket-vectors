# Voice clips

Two tools make the spoken audio with CMU Flite 2.2 (Debian / Ubuntu: `apt install flite`). Their
output is committed; neither tool is run by the build, and Flite is not shipped or linked. The
licence notes are in `port/licenses/`.

## GPWS callouts: `make_voice_clips.py`

```bash
python3 tools/audio/make_voice_clips.py
```

One 22,050 Hz 16-bit mono WAV per callout in `assets/audio/voice/`, loaded by
`src/audio/VoiceBank.cpp`.

## Radio voices: `make_radio_clips.py`

```bash
python3 tools/audio/make_radio_clips.py
```

One file per voice in `assets/audio/radio/`: `tower.bin` and `pilot1.bin` to `pilot3.bin`. The
files are named by role, so a voice can be changed in the tool's `VOICES` table without touching
code. The tool prints clips, seconds and size per voice and fails when the files together are over
3,000,000 bytes. The same input gives the same bytes.

- `--voice NAME` makes one file only.
- `--out DIR` writes somewhere else.
- `--wav DIR` also writes every clip as `DIR/<voice>/<KEY>.wav`, for listening.
- `--words FILE` reads another word list.
- `--selftest` checks the mu-law coder against its decoder.

The words are in `radio_words.txt`, which explains its own format. A section of it says which files
get a word: `[both]` all four, `[tower]` only `tower.bin`, `[pilot]` the three pilots' and
`[player]` only `pilot1.bin`, the voice the player always speaks with, so the player's own words take
their room once. A new airline, aircraft type or field needs a line there, spelled as the game shows
it, and new files. A call with a word that has no clip stays text only. To see what Flite says for a
word:

```bash
flite -voice slt -t "keep Corvallis tight" -ps -o none
```

Each word is spoken in the middle of a carrier sentence and cut out of it. It is then band-limited
(300 Hz to 3.4 kHz), resampled to 8 kHz, lifted by 3 dB around 2.2 kHz, trimmed, levelled to
-16 dBFS RMS with a soft limiter at -1 dBFS, and given a 4 ms fade and 3 ms of silence at each end.

### File format

All numbers are little endian. There are three parts, with nothing between or after them.

Header, 16 bytes:

| Bytes | Type | Content |
|---|---|---|
| 0..7 | char[8] | `PVRADIO1` |
| 8..11 | u32 | number of clips |
| 12..15 | u32 | sample rate in Hz, 8000 |

Index, 32 bytes per clip, strictly ascending by word (byte order, as `strcmp`):

| Bytes | Type | Content |
|---|---|---|
| 0..23 | char[24] | word or phrase, upper case ASCII, NUL padded, at most 23 characters |
| 24..27 | u32 | offset of the clip in bytes from the start of the data block |
| 28..29 | u16 | length in samples (one byte each), 1..65535 |
| 30..31 | u16 | flags: bit 0, "groups": a number after this name is said in groups (airlines); other bits 0 |

Data block, directly after the index: G.711 mu-law, mono, one byte per sample.
