//go:build arm64 && !purego

#include "textflag.h"

// func upRowNEON(dst, near, far *byte, n8 int)
// The outputs 2i and 2i+1 of the source pixels i = 1 to 8·n8 (dst points
// at output 2; near and far at source pixel 0): v = 3·near + far, then
// (v[i-1] + 3v[i] + 8) >> 4 and (3v[i] + v[i+1] + 8) >> 4, interleaved.
TEXT ·upRowNEON(SB), NOSPLIT, $0-32
	MOVD	dst+0(FP), R0
	MOVD	near+8(FP), R1
	MOVD	far+16(FP), R4
	MOVD	n8+24(FP), R7
	ADD	$1, R1, R2
	ADD	$2, R1, R3
	ADD	$1, R4, R5
	ADD	$2, R4, R6
uploop:
	VLD1.P	8(R1), [V0.B8]
	VLD1.P	8(R2), [V1.B8]
	VLD1.P	8(R3), [V2.B8]
	VLD1.P	8(R4), [V3.B8]
	VLD1.P	8(R5), [V4.B8]
	VLD1.P	8(R6), [V5.B8]
	VUXTL	V0.B8, V0.H8
	VUXTL	V3.B8, V3.H8
	VSHL	$1, V0.H8, V6.H8
	VADD	V6.H8, V0.H8, V0.H8
	VADD	V3.H8, V0.H8, V0.H8 // v[i-1]
	VUXTL	V1.B8, V1.H8
	VUXTL	V4.B8, V4.H8
	VSHL	$1, V1.H8, V6.H8
	VADD	V6.H8, V1.H8, V1.H8
	VADD	V4.H8, V1.H8, V1.H8 // v[i]
	VUXTL	V2.B8, V2.H8
	VUXTL	V5.B8, V5.H8
	VSHL	$1, V2.H8, V6.H8
	VADD	V6.H8, V2.H8, V2.H8
	VADD	V5.H8, V2.H8, V2.H8 // v[i+1]
	VSHL	$1, V1.H8, V6.H8
	VADD	V6.H8, V1.H8, V1.H8 // 3v[i]
	VADD	V1.H8, V0.H8, V0.H8 // even
	VADD	V1.H8, V2.H8, V2.H8 // odd
	WORD	$0x0F0C8C07 // RSHRN V7.8B, V0.8H, #4
	WORD	$0x0F0C8C50 // RSHRN V16.8B, V2.8H, #4
	VZIP1	V16.B16, V7.B16, V17.B16
	VST1.P	[V17.B16], 16(R0)
	SUBS	$1, R7, R7
	BNE	uploop
	RET
