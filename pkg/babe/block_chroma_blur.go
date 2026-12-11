package babe

// The block mode's chroma blurred (blockChromaBlurDefault). The
// block mode codes its chroma in solid blocks (8x8 and 4x4 at
// macroblocks of 8, 4x4 and 2x2 at 4): on skin and walls they show as
// coloured patches that ripple from frame to frame. A box blur of radius 2
// (boxBlurPlane: NEON, SSE2) takes their steps out: on camera frames the
// chroma's PSNR +2.0-2.6 dB at 3-9.5 KB, on Kodak +0.9-1.5 dB, the luma
// untouched. Drawing the solid blocks as Coons patches between junctions
// (as split's leaves) gave about as much at three times the cost; radii
// 1, 3 and 4 less. Block video keeps its chroma as decoded: its frames
// are references, and its atlases hold unrelated tiles side by side.

// blockChromaBlurDefault is the radius of the box blurring the block
// mode's chroma at macroblocks of 4 and 8 (none in block video).
const blockChromaBlurDefault = 2
