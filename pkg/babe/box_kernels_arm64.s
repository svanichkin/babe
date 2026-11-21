//go:build arm64 && !purego

#include "textflag.h"

// func box3RowNEON(p, c, n, o *byte, cnt int): o[i] = (the 3x3 sum around
// x = i+1 + 4) / 9 for i < cnt (a multiple of 16), as (s+4)·7282 >> 16.
TEXT ·box3RowNEON(SB), NOSPLIT, $0-40
	MOVD	p+0(FP), R0
	MOVD	c+8(FP), R1
	MOVD	n+16(FP), R2
	MOVD	o+24(FP), R3
	MOVD	cnt+32(FP), R4
	CBZ	R4, b3done
	MOVW	$4, R5
	VDUP	R5, V30.H8
	MOVW	$7282, R5
	VDUP	R5, V31.H8
b3loop:
	// Columns x-1, x, x+1 of the three rows.
	VLD1	(R0), [V0.B16]
	ADD	$1, R0, R6
	VLD1	(R6), [V1.B16]
	ADD	$2, R0, R6
	VLD1	(R6), [V2.B16]
	VLD1	(R1), [V3.B16]
	ADD	$1, R1, R6
	VLD1	(R6), [V4.B16]
	ADD	$2, R1, R6
	VLD1	(R6), [V5.B16]
	VLD1	(R2), [V6.B16]
	ADD	$1, R2, R6
	VLD1	(R6), [V7.B16]
	ADD	$2, R2, R6
	VLD1	(R6), [V8.B16]
	// Low and high halves widened to 16 bits and summed.
	VUXTL	V0.B8, V10.H8
	VUXTL2	V0.B16, V11.H8
	VUADDW	V1.B8, V10.H8, V10.H8
	VUADDW2	V1.B16, V11.H8, V11.H8
	VUADDW	V2.B8, V10.H8, V10.H8
	VUADDW2	V2.B16, V11.H8, V11.H8
	VUADDW	V3.B8, V10.H8, V10.H8
	VUADDW2	V3.B16, V11.H8, V11.H8
	VUADDW	V4.B8, V10.H8, V10.H8
	VUADDW2	V4.B16, V11.H8, V11.H8
	VUADDW	V5.B8, V10.H8, V10.H8
	VUADDW2	V5.B16, V11.H8, V11.H8
	VUADDW	V6.B8, V10.H8, V10.H8
	VUADDW2	V6.B16, V11.H8, V11.H8
	VUADDW	V7.B8, V10.H8, V10.H8
	VUADDW2	V7.B16, V11.H8, V11.H8
	VUADDW	V8.B8, V10.H8, V10.H8
	VUADDW2	V8.B16, V11.H8, V11.H8
	VADD	V30.H8, V10.H8, V10.H8
	VADD	V30.H8, V11.H8, V11.H8
	// (s+4)·7282 >> 16, narrowed to bytes.
	VUMULL	V31.H4, V10.H4, V12.S4
	VUMULL2	V31.H8, V10.H8, V13.S4
	VUMULL	V31.H4, V11.H4, V14.S4
	VUMULL2	V31.H8, V11.H8, V15.S4
	VSHRN	$16, V12.S4, V12.H4
	VSHRN2	$16, V13.S4, V12.H8
	VSHRN	$16, V14.S4, V14.H4
	VSHRN2	$16, V15.S4, V14.H8
	VXTN	V12.H8, V16.B8
	VXTN2	V14.H8, V16.B16
	VST1.P	[V16.B16], 16(R3)
	ADD	$16, R0, R0
	ADD	$16, R1, R1
	ADD	$16, R2, R2
	SUBS	$16, R4, R4
	BNE	b3loop
b3done:
	RET

// PFX16 turns the eight uint16 lanes of X into their inclusive prefix sums.
#define PFX16(X) \
	VEXT	$14, X.B16, V31.B16, V12.B16; VADD V12.H8, X.H8, X.H8; \
	VEXT	$12, X.B16, V31.B16, V12.B16; VADD V12.H8, X.H8, X.H8; \
	VEXT	$8, X.B16, V31.B16, V12.B16; VADD V12.H8, X.H8, X.H8

// PFX32 turns the four uint32 lanes of X into their inclusive prefix sums.
#define PFX32(X) \
	VEXT	$12, X.B16, V31.B16, V12.B16; VADD V12.S4, X.S4, X.S4; \
	VEXT	$8, X.B16, V31.B16, V12.B16; VADD V12.S4, X.S4, X.S4

// SATGRP adds four entries {Σv | Σsm<<32, Σv²} (as uint32 lanes vp, smp,
// sqp, 0), interleaved by zips, to the row above (R7) and stores them (R8).
#define SATGRP(VP, SMP, SQ) \
	VZIP1	SMP.S4, VP.S4, V20.S4; VZIP1 V31.S4, SQ.S4, V21.S4; \
	VZIP2	SMP.S4, VP.S4, V22.S4; VZIP2 V31.S4, SQ.S4, V23.S4; \
	VZIP1	V21.D2, V20.D2, V16.D2; VZIP2 V21.D2, V20.D2, V17.D2; \
	VZIP1	V23.D2, V22.D2, V18.D2; VZIP2 V23.D2, V22.D2, V19.D2; \
	VLD1.P	64(R7), [V24.S4, V25.S4, V26.S4, V27.S4]; \
	VADD	V24.S4, V16.S4, V16.S4; VADD V25.S4, V17.S4, V17.S4; \
	VADD	V26.S4, V18.S4, V18.S4; VADD V27.S4, V19.S4, V19.S4; \
	VST1.P	[V16.S4, V17.S4, V18.S4, V19.S4], 64(R8)

// func satRowsNEON(src, sm *byte, W int, sat *[2]uint64, rows int)
// sat points at entry (0, 1) of a 65x65 summed-area table; the first rows
// rows of a tile 64 pixels wide are summed into rows 1... Every sum of a
// tile stays below 2^32, so the uint64 halves add as uint32 lanes.
TEXT ·satRowsNEON(SB), NOSPLIT, $0-40
	MOVD	src+0(FP), R0
	MOVD	sm+8(FP), R1
	MOVD	W+16(FP), R2
	MOVD	sat+24(FP), R3
	MOVD	rows+32(FP), R4
	CBZ	R4, satdone
	VEOR	V31.B16, V31.B16, V31.B16
satrow:
	MOVD	R0, R5
	MOVD	R1, R6
	MOVD	R3, R7
	ADD	$1040, R3, R8
	VEOR	V30.B16, V30.B16, V30.B16
	VEOR	V29.B16, V29.B16, V29.B16
	VEOR	V28.B16, V28.B16, V28.B16
	MOVD	$4, R9
satchunk:
	VLD1.P	16(R5), [V0.B16]
	VLD1.P	16(R6), [V1.B16]
	VUXTL	V0.B8, V2.H8
	VUXTL2	V0.B16, V3.H8
	VUXTL	V1.B8, V4.H8
	VUXTL2	V1.B16, V5.H8
	PFX16(V2)
	PFX16(V3)
	PFX16(V4)
	PFX16(V5)
	VADD	V30.H8, V2.H8, V2.H8
	VDUP	V2.H[7], V30.H8
	VADD	V30.H8, V3.H8, V3.H8
	VDUP	V3.H[7], V30.H8
	VADD	V29.H8, V4.H8, V4.H8
	VDUP	V4.H[7], V29.H8
	VADD	V29.H8, V5.H8, V5.H8
	VDUP	V5.H[7], V29.H8
	VUMULL	V0.B8, V0.B8, V6.H8
	VUMULL2	V0.B16, V0.B16, V7.H8
	VUXTL	V6.H4, V8.S4
	VUXTL2	V6.H8, V9.S4
	VUXTL	V7.H4, V10.S4
	VUXTL2	V7.H8, V11.S4
	PFX32(V8)
	PFX32(V9)
	PFX32(V10)
	PFX32(V11)
	VADD	V28.S4, V8.S4, V8.S4
	VDUP	V8.S[3], V28.S4
	VADD	V28.S4, V9.S4, V9.S4
	VDUP	V9.S[3], V28.S4
	VADD	V28.S4, V10.S4, V10.S4
	VDUP	V10.S[3], V28.S4
	VADD	V28.S4, V11.S4, V11.S4
	VDUP	V11.S[3], V28.S4
	VUXTL	V2.H4, V13.S4
	VUXTL	V4.H4, V14.S4
	SATGRP(V13, V14, V8)
	VUXTL2	V2.H8, V13.S4
	VUXTL2	V4.H8, V14.S4
	SATGRP(V13, V14, V9)
	VUXTL	V3.H4, V13.S4
	VUXTL	V5.H4, V14.S4
	SATGRP(V13, V14, V10)
	VUXTL2	V3.H8, V13.S4
	VUXTL2	V5.H8, V14.S4
	SATGRP(V13, V14, V11)
	SUBS	$1, R9, R9
	BNE	satchunk
	ADD	R2, R0, R0
	ADD	R2, R1, R1
	ADD	$1040, R3, R3
	SUBS	$1, R4, R4
	BNE	satrow
satdone:
	RET

// C2SUM sums the 2x2 cells of sixteen columns: rows A and B into eight
// uint16 lanes of D.
#define C2SUM(A, B, D) \
	VUXTL	A.B8, V8.H8; VUXTL2 A.B16, V9.H8; \
	VUADDW	B.B8, V8.H8, V8.H8; VUADDW2 B.B16, V9.H8, V9.H8; \
	VADDP	V9.H8, V8.H8, D.H8

// func cell2SumsNEON(src *byte, W int, dst *uint16)
TEXT ·cell2SumsNEON(SB), NOSPLIT, $0-24
	MOVD	src+0(FP), R0
	MOVD	W+8(FP), R1
	MOVD	dst+16(FP), R2
	MOVD	$32, R3
c2loop:
	ADD	R1, R0, R4
	VLD1	(R0), [V0.B16, V1.B16, V2.B16, V3.B16]
	VLD1	(R4), [V4.B16, V5.B16, V6.B16, V7.B16]
	C2SUM(V0, V4, V16)
	C2SUM(V1, V5, V17)
	C2SUM(V2, V6, V18)
	C2SUM(V3, V7, V19)
	VST1.P	[V16.H8, V17.H8, V18.H8, V19.H8], 64(R2)
	ADD	R1<<1, R0, R0
	SUBS	$1, R3, R3
	BNE	c2loop
	RET

// BLUROUT writes (the uint16 sums L, H) · inv (V30) + 2^15 >> 16 (V29: 2^15
// in uint32 lanes) as 16 bytes to (R).
#define BLUROUT(L, H, R) \
	VUMULL	V30.H4, L.H4, V12.S4; VUMULL2 V30.H8, L.H8, V13.S4; \
	VUMULL	V30.H4, H.H4, V14.S4; VUMULL2 V30.H8, H.H8, V15.S4; \
	VADD	V29.S4, V12.S4, V12.S4; VADD V29.S4, V13.S4, V13.S4; \
	VADD	V29.S4, V14.S4, V14.S4; VADD V29.S4, V15.S4, V15.S4; \
	VSHRN	$16, V12.S4, V12.H4; VSHRN2 $16, V13.S4, V12.H8; \
	VSHRN	$16, V14.S4, V14.H4; VSHRN2 $16, V15.S4, V14.H8; \
	VXTN	V12.H8, V16.B8; VXTN2 V14.H8, V16.B16; \
	VST1.P	[V16.B16], 16(R)

// func hBlurNEON(row, out *byte, taps, inv, cnt int): out[i] = (Σ row[i..
// i+taps-1]·inv + 2^15) >> 16 for i < cnt (a multiple of 16).
TEXT ·hBlurNEON(SB), NOSPLIT, $0-40
	MOVD	row+0(FP), R0
	MOVD	out+8(FP), R1
	MOVD	taps+16(FP), R2
	MOVD	inv+24(FP), R3
	MOVD	cnt+32(FP), R4
	CBZ	R4, hbdone
	VDUP	R3, V30.H8
	MOVW	$32768, R5
	VDUP	R5, V29.S4
hbloop:
	VEOR	V0.B16, V0.B16, V0.B16
	VEOR	V1.B16, V1.B16, V1.B16
	MOVD	R0, R6
	MOVD	R2, R7
hbtap:
	VLD1	(R6), [V2.B16]
	ADD	$1, R6, R6
	VUADDW	V2.B8, V0.H8, V0.H8
	VUADDW2	V2.B16, V1.H8, V1.H8
	SUBS	$1, R7, R7
	BNE	hbtap
	BLUROUT(V0, V1, R1)
	ADD	$16, R0, R0
	SUBS	$16, R4, R4
	BNE	hbloop
hbdone:
	RET

// func vBlurNEON(col *uint16, add, sub, out *byte, inv, cnt int): out[i] =
// (col[i]·inv + 2^15) >> 16, then col[i] += add[i] - sub[i], for i < cnt
// (a multiple of 16).
TEXT ·vBlurNEON(SB), NOSPLIT, $0-48
	MOVD	col+0(FP), R0
	MOVD	add+8(FP), R1
	MOVD	sub+16(FP), R2
	MOVD	out+24(FP), R3
	MOVD	inv+32(FP), R4
	MOVD	cnt+40(FP), R5
	CBZ	R5, vbdone
	VDUP	R4, V30.H8
	MOVW	$32768, R6
	VDUP	R6, V29.S4
vbloop:
	VLD1	(R0), [V0.H8, V1.H8]
	BLUROUT(V0, V1, R3)
	VLD1.P	16(R1), [V2.B16]
	VLD1.P	16(R2), [V3.B16]
	VUADDW	V2.B8, V0.H8, V0.H8
	VUADDW2	V2.B16, V1.H8, V1.H8
	VUXTL	V3.B8, V4.H8
	VUXTL2	V3.B16, V5.H8
	VSUB	V4.H8, V0.H8, V0.H8
	VSUB	V5.H8, V1.H8, V1.H8
	VST1.P	[V0.H8, V1.H8], 32(R0)
	SUBS	$16, R5, R5
	BNE	vbloop
vbdone:
	RET
