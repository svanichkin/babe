//go:build arm64 && !purego

#include "textflag.h"

// func vsumNEON(rows **byte, wts *uint16, k int, dst *uint16, n int):
// dst[i] = Σ wts[j]·rows[j][i] for j < k (1 or more), i < n (a multiple of
// 16), in uint16 (an area's weights sum to 256).
TEXT ·vsumNEON(SB), NOSPLIT, $0-40
	MOVD	rows+0(FP), R0
	MOVD	wts+8(FP), R1
	MOVD	k+16(FP), R2
	MOVD	dst+24(FP), R3
	MOVD	n+32(FP), R4
	CBZ	R4, vdone
	MOVD	ZR, R5 // the offset into the rows
vchunk:
	VEOR	V4.B16, V4.B16, V4.B16
	VEOR	V5.B16, V5.B16, V5.B16
	MOVD	R0, R6 // the row pointers
	MOVD	R1, R7 // the weights
	MOVD	R2, R8 // taps left
vtap:
	MOVD.P	8(R6), R9
	MOVHU.P	2(R7), R10
	ADD	R5, R9, R9
	VLD1	(R9), [V0.B16]
	VDUP	R10, V30.H8
	VUXTL	V0.B8, V1.H8
	VUXTL2	V0.B16, V2.H8
	VMLA	V30.H8, V1.H8, V4.H8
	VMLA	V30.H8, V2.H8, V5.H8
	SUBS	$1, R8, R8
	BNE	vtap
	VST1.P	[V4.H8, V5.H8], 32(R3)
	ADD	$16, R5, R5
	CMP	R4, R5
	BLT	vchunk
vdone:
	RET

// func interleave3NEON(o, a, b, c *byte, n int): o[3i..3i+2] = a[i], b[i],
// c[i] for i < n (a multiple of 16).
TEXT ·interleave3NEON(SB), NOSPLIT, $0-40
	MOVD	o+0(FP), R0
	MOVD	a+8(FP), R1
	MOVD	b+16(FP), R2
	MOVD	c+24(FP), R3
	MOVD	n+32(FP), R4
	CBZ	R4, idone
iloop:
	VLD1.P	16(R1), [V0.B16]
	VLD1.P	16(R2), [V1.B16]
	VLD1.P	16(R3), [V2.B16]
	VST3.P	[V0.B16, V1.B16, V2.B16], 48(R0)
	SUBS	$16, R4, R4
	BNE	iloop
idone:
	RET
