//go:build arm64 && !purego

#include "textflag.h"

// func pyr2NEON(r0, r1 *byte, sum *uint16, lo, hi *byte, n int):
// for each 2x2 block of rows r0 and r1 (n blocks, a multiple of 16): its
// sum, least and greatest value.
TEXT ·pyr2NEON(SB), NOSPLIT, $0-48
	MOVD	r0+0(FP), R0
	MOVD	r1+8(FP), R1
	MOVD	sum+16(FP), R2
	MOVD	lo+24(FP), R3
	MOVD	hi+32(FP), R4
	MOVD	n+40(FP), R5
	CBZ	R5, done
loop:
	VLD1.P	32(R0), [V0.B16, V1.B16]
	VLD1.P	32(R1), [V2.B16, V3.B16]
	// sums: the rows widened and added, then neighbours paired
	VUXTL	V0.B8, V4.H8
	VUXTL2	V0.B16, V5.H8
	VUXTL	V1.B8, V6.H8
	VUXTL2	V1.B16, V7.H8
	VUXTL	V2.B8, V8.H8
	VUXTL2	V2.B16, V9.H8
	VUXTL	V3.B8, V10.H8
	VUXTL2	V3.B16, V11.H8
	VADD	V8.H8, V4.H8, V4.H8
	VADD	V9.H8, V5.H8, V5.H8
	VADD	V10.H8, V6.H8, V6.H8
	VADD	V11.H8, V7.H8, V7.H8
	VADDP	V5.H8, V4.H8, V12.H8
	VADDP	V7.H8, V6.H8, V13.H8
	VST1.P	[V12.H8, V13.H8], 32(R2)
	// extremes: the rows' first, then neighbours paired
	VUMIN	V2.B16, V0.B16, V14.B16
	VUMIN	V3.B16, V1.B16, V15.B16
	VUMINP	V15.B16, V14.B16, V16.B16
	VST1.P	[V16.B16], 16(R3)
	VUMAX	V2.B16, V0.B16, V17.B16
	VUMAX	V3.B16, V1.B16, V18.B16
	VUMAXP	V18.B16, V17.B16, V19.B16
	VST1.P	[V19.B16], 16(R4)
	SUBS	$16, R5, R5
	BNE	loop
done:
	RET
