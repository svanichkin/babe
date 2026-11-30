# Block format (BBL1)

The block mode (`-b`, `ModeBlock`) writes BBL1. The encoder uses byte-symbol range
coding for each of the five streams in each channel (or, for the value
streams, contexts of the delta before, when that is smaller). Each block of up
to 32 KiB gets a static frequency table. If the result is not smaller than the
original stream, it stores raw bytes. Streams of five bytes or fewer are stored
raw immediately.

Encoding and decoding process independent streams with up to four workers and
reuse output buffers. Payloads smaller than 16 KiB stay serial. Setting the
encoder/decoder's `Parallel` field to false also disables entropy workers.

The format is still changing; files of one build need not decode in another.

Fixed-width multibyte integers are unsigned, big-endian. Block pattern streams
are MSB-first. Method 16 uses unsigned varints and a bitmap as specified below.

| Field | Bytes | Meaning |
|---|---:|---|
| Magic | 4 | ASCII `BBL1` |
| Block sizes | 1 | small block size in the high nibble, macro block size in the low |
| Channel mask | 1 | below |
| Width, height | variable | unsigned varints |
| Channel records | variable | Y, then Cb and Cr if their mask bits are set |

A picture whose sides are not multiples of 4 is coded padded to them, its last
column and row repeated. Its magic is `BBP1`, then a byte: the columns added in
the high four bits, the rows in the low; the rest is the padded picture's file
less its magic.

Channel mask bits 0, 1, 2 indicate the three color streams respectively. The
first is required. Bit 3 indicates the reversible lossless RGB transform below;
without it the streams use the original Y/Cb/Cr interpretation. Bit 4 marks
predicted values (`-cpred`), bit 5 glyph tiles (`-cglyph`), bit 6 merged flat
macroblocks (below). Bit 7 is invalid. Lossless mode requires small blocks of 1, macroblocks of 2, and either
all three channels or the first channel alone (for an already grayscale input).
Each channel record begins with the block count (unsigned varint), followed by five streams:

1. Macro block size flags (one bit per macro group).
2. Block type flags (one bit per block; 1 means a two-tone pattern).
3. Pattern bits (only for pattern blocks).
4. Delta-coded foreground levels (one byte per block).
5. Delta-coded background levels (one byte per pattern block).

With bit 6 (merged flat macroblocks, lossy only, macroblocks larger than
small blocks) each channel's size flags start with one bit: 0, the size flags
follow as above; 1, a quadtree of merge flags over the grid of macroblocks
follows, then the size flags of the macroblocks not merged. The quadtree
covers the grid in groups of 8×8 macroblocks, row by row; a group lying
wholly within the grid has a flag (1: merged), and a group not merged, or
not wholly within the grid, has its four quarters in turn (top left, top
right, bottom left, bottom right), down to groups of 2×2. A merged group is
one solid block of one value: it has no size flags, one type flag (0) and
one foreground level, at the place of its top-left macroblock in the
stream's order; its other macroblocks have nothing.

Each stream contains its raw length (unsigned varint), a one-byte method, the
stored length (unsigned varint) and `stored length` bytes. An empty stream has
no method and no stored length; a raw one (method 255) has no stored length.
Methods:

| Method | Representation |
|---:|---|
| 0 | Read compatibility: adaptive binary range coding, no previous-byte context |
| 4 | Read compatibility: range context is the high nibble of the preceding byte |
| 8 | Read compatibility: range context is the whole preceding byte |
| 16 | Byte-symbol range coding with a static model per block; current encoder |
| 17 | Byte-symbol range coding of within-glyph foreground/background differences |
| 254 | Read compatibility: Zstd frame |
| 255 | Raw bytes; stored and raw lengths must be equal |

## Byte-symbol range coding (method 16)

Split the declared raw length into consecutive blocks of at most 32,768 bytes.
Each block starts with a one-byte kind:

| Kind | Following data |
|---:|---|
| 0 | Raw bytes, exactly the decoded block length |
| 1 | One byte repeated for the entire decoded block |
| 2 | Stored length (4 bytes), 32-byte symbol bitmap, frequencies, range data |
| 3 | Stored length (4 bytes), symbol count (1 byte, 2–31), sorted symbol bytes, frequencies, range data |

For kinds 2 and 3 the stored length includes everything after the length field
in that block. Bitmap bit `i % 8` of byte `i / 8` marks symbol `i`. Enumerate
present symbols in ascending order. Store the frequency of every symbol except
the last as an unsigned base-128 varint (low seven bits first, high bit means
continuation). Frequencies are positive and sum to 4096; the last is implied.
The encoder reserves one count per present symbol, then distributes the
remaining counts proportionally using cumulative integer rounding.

The interval starts at `0xffffffff`, low at zero. For each byte:
`unit = interval >> 12`, `low += cumulative[symbol] * unit`, and
`interval = frequency[symbol] * unit`. While the interval is below `1 << 24`,
shift it by eight and emit a byte with carry propagation. Five final low shifts
terminate the range data, followed by two zero guard bytes. The range data
starts with zero. The decoder initializes its code from the next four bytes,
uses `code / unit` to look up a symbol in a 4096-entry table, subtracts the
cumulative interval and normalizes. At completion the code must be zero and
exactly the two zero guard bytes must remain unread. These guards allow a
speculative normalization read within the stored buffer.

The encoder can store an individual block raw or as a repeated byte. It also
falls back to method 255 if the whole method-16 stream is not smaller than raw.
No Zstd or alternative context-model search is performed.

## Within-glyph contrast (method 17)

Method 17 is valid only for stream 5 (background levels). Its byte-range
representation is identical to method 16, but the symbols are `FG - BG` modulo
256 for each pattern glyph, rather than deltas between successive backgrounds.
After decompressing the channel streams, accumulate the foreground deltas from
zero. For each foreground whose type bit is 1, consume one contrast byte and
recover `BG = FG - contrast` modulo 256. Convert these backgrounds back to the
original delta stream, starting from zero.
There must be exactly one contrast byte per set type bit within the block count.

The encoder estimates both predictors' range-coded sizes from the normalized
frequency models, including model headers, and chooses method 17 when its
estimate is at least two bytes smaller. Only that candidate is range-encoded;
the original raw bytes are stored if the result is not smaller than raw.
The estimate avoids compressing each background stream twice, but does not
guarantee the absolute smaller of the two packed representations for every
input. It tries this for macroblocks of at least 4 pixels. The 1×1/2×2 path,
including lossless q100, keeps its existing representation to avoid the extra
prediction pass. This changes storage only; every reconstructed pixel is
unchanged. Decoders without method-17 support reject these new streams.

## Legacy binary range coding (methods 0, 4, 8)

For each legacy range stream, probabilities reset to 1024 out of 2048. Each context has
a binary tree for the eight bits of a byte. The initial previous byte is zero.
The probability update shifts by 5. The 32-bit interval is normalized below
`1 << 24`, with bytewise carry propagation. Five final shifts terminate the
stream. The implementation follows the carry convention of Igor Pavlov's
public-domain [LZMA SDK](https://github.com/ip7z/7zip/blob/main/C/LzmaEnc.c),
without its dictionary or match model.

The payload is reconstructed from the header, channel block counts and each
stream's raw length/data, discarding the container's method and stored length
fields. Its structure is validated before block decoding. Trailing bytes, unknown methods, inconsistent block/mask
counts and truncated streams are errors. Image dimensions are limited to
67,108,864 pixels, and decompressed payloads to 1 GiB.

## Quantization

At qualities 0–99 quantization happens before entropy coding, so the decoder needs no quality or
quantization setting. The encoder rounds each block's final levels to the nearest
multiple of the step, with half steps rounded upward and values clamped to 255:

At quality 0 the steps are 32 for luma and 16 for chroma. For qualities 1–99,
the encoder interpolates integer steps and block thresholds through an
empirical quality profile. Low-contrast 2×2 luma groups may be averaged and
low-contrast chroma blocks may be stored as solid colors; these effects diminish
at higher qualities. At quality 0, complete 2×2 luma groups are averaged and
8×8 macroblocks are used where they fit. If either image dimension is not a
multiple of four, 1×1 edge blocks preserve pixels that older encoders omitted.
These are encoder choices within the existing block format. Exact file size,
visual quality and their ordering between adjacent levels are not guaranteed.
If both rounded levels are equal, the block becomes solid; no pattern bits or
background entry are emitted. BW stores only Y. At qualities below 90 the decoded
image can differ from previous builds at the same numeric quality. Entropy coding
and PNG compression add no further loss. For blocks of 3×3 or larger, if the
rounded-down mean equals the minimum and classifying at that mean would make a
nonuniform block solid, the encoder retries the split for level spreads of at
least 8. Smaller spreads may still be represented as solid in lossy modes.

## Lossless quality 100

This mode uses the same channel streams, block flags, masks, delta levels
and entropy compression as the lossy modes. Channel mask bit 3 selects an
invertible color transform: the three channels are `G`, `B-G+128` and
`R-G+128`, with arithmetic modulo 256. Decode uses `G`, `B=G+Cb-128` and
`R=G+Cr-128`, also modulo 256. For an already grayscale image, the single G
channel can be stored and replicated to RGB.

There is no level quantization. A 2×2 macroblock is encoded as one solid or
two-tone block only if its channel samples contain at most two distinct byte
values. Otherwise it is subdivided into four exact 1×1 blocks. Thus every
decoded 8-bit RGB sample equals the input RGB sample. The alpha channel is not
encoded: transparent images and 16-bit input images are rejected at q100. BW
mode rejects a color image at q100 because converting it to grayscale is lossy.
JPEG sources are compared after decoding to 8-bit RGB; original JPEG bytes,
metadata and precision beyond those RGB bytes are not preserved.
