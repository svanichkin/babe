//go:build arm64 && !purego

#include "textflag.h"

// MUL8 widens the eight uint16 lanes of R times the weight W (H8) into the
// 32-bit products LO (lanes 0-3) and HI (4-7).
#define MUL8(W, R, LO, HI) \
	VUMULL	W.H4, R.H4, LO.S4; \
	VUMULL2	W.H8, R.H8, HI.S4

// NARROW rounds the 32-bit sums A, B (lanes 0-7) and C, D (8-15) >> 16 into
// the bytes of OUT.
#define NARROW(A, B, C, D, OUT) \
	VADD	V29.S4, A.S4, A.S4; \
	VADD	V29.S4, B.S4, B.S4; \
	VADD	V29.S4, C.S4, C.S4; \
	VADD	V29.S4, D.S4, D.S4; \
	VSHRN	$16, A.S4, V20.H4; \
	VSHRN2	$16, B.S4, V20.H8; \
	VSHRN	$16, C.S4, V21.H4; \
	VSHRN2	$16, D.S4, V21.H8; \
	VXTN	V20.H8, OUT.B8; \
	VXTN2	V21.H8, OUT.B16

// func lerp2NEON(r0, r1 *uint16, o *byte, w0, w1 uint32, n int):
// o[i] = (w0·r0[i] + w1·r1[i] + 2^15) >> 16 for i < n (a multiple of 16).
TEXT ·lerp2NEON(SB), NOSPLIT, $0-40
	MOVD	r0+0(FP), R0
	MOVD	r1+8(FP), R1
	MOVD	o+16(FP), R2
	MOVWU	w0+24(FP), R3
	MOVWU	w1+28(FP), R4
	MOVD	n+32(FP), R5
	CBZ	R5, l2done
	VDUP	R3, V30.H8
	VDUP	R4, V31.H8
	MOVW	$32768, R6
	VDUP	R6, V29.S4
l2loop:
	VLD1.P	32(R0), [V0.H8, V1.H8]
	VLD1.P	32(R1), [V2.H8, V3.H8]
	MUL8(V30, V0, V4, V5)
	MUL8(V30, V1, V6, V7)
	MUL8(V31, V2, V8, V9)
	MUL8(V31, V3, V10, V11)
	VADD	V8.S4, V4.S4, V4.S4
	VADD	V9.S4, V5.S4, V5.S4
	VADD	V10.S4, V6.S4, V6.S4
	VADD	V11.S4, V7.S4, V7.S4
	NARROW(V4, V5, V6, V7, V22)
	VST1.P	[V22.B16], 16(R2)
	SUBS	$16, R5, R5
	BNE	l2loop
l2done:
	RET

// func lerp3NEON(r0, r1, r2 *uint16, o *byte, w0, w1, w2 uint32, n int):
// lerp2NEON of three rows.
TEXT ·lerp3NEON(SB), NOSPLIT, $0-56
	MOVD	r0+0(FP), R0
	MOVD	r1+8(FP), R1
	MOVD	r2+16(FP), R7
	MOVD	o+24(FP), R2
	MOVWU	w0+32(FP), R3
	MOVWU	w1+36(FP), R4
	MOVWU	w2+40(FP), R8
	MOVD	n+48(FP), R5
	CBZ	R5, l3done
	VDUP	R3, V30.H8
	VDUP	R4, V31.H8
	VDUP	R8, V28.H8
	MOVW	$32768, R6
	VDUP	R6, V29.S4
l3loop:
	VLD1.P	32(R0), [V0.H8, V1.H8]
	VLD1.P	32(R1), [V2.H8, V3.H8]
	VLD1.P	32(R7), [V12.H8, V13.H8]
	MUL8(V30, V0, V4, V5)
	MUL8(V30, V1, V6, V7)
	MUL8(V31, V2, V8, V9)
	MUL8(V31, V3, V10, V11)
	VADD	V8.S4, V4.S4, V4.S4
	VADD	V9.S4, V5.S4, V5.S4
	VADD	V10.S4, V6.S4, V6.S4
	VADD	V11.S4, V7.S4, V7.S4
	MUL8(V28, V12, V8, V9)
	MUL8(V28, V13, V10, V11)
	VADD	V8.S4, V4.S4, V4.S4
	VADD	V9.S4, V5.S4, V5.S4
	VADD	V10.S4, V6.S4, V6.S4
	VADD	V11.S4, V7.S4, V7.S4
	NARROW(V4, V5, V6, V7, V22)
	VST1.P	[V22.B16], 16(R2)
	SUBS	$16, R5, R5
	BNE	l3loop
l3done:
	RET
