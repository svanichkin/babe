//go:build arm64 && !purego

#include "textflag.h"

// func grainAddNEON(p *byte, s, t *int16, n int)
// p[i] = clamp(p[i] + (s[i]·t[i] + 2^13) >> 14), eight a step.
TEXT ·grainAddNEON(SB), NOSPLIT, $0-32
	MOVD	p+0(FP), R0
	MOVD	s+8(FP), R1
	MOVD	t+16(FP), R2
	MOVD	n+24(FP), R3
	CBZ	R3, gadone
	MOVW	$8192, R4
	VDUP	R4, V30.S4
galoop:
	VLD1	(R0), [V0.B8]
	VLD1.P	16(R1), [V1.H8]
	VLD1.P	16(R2), [V2.H8]
	VSXTL	V1.H4, V3.S4
	VSXTL2	V1.H8, V4.S4
	VSXTL	V2.H4, V5.S4
	VSXTL2	V2.H8, V6.S4
	VMUL	V5.S4, V3.S4, V3.S4
	VMUL	V6.S4, V4.S4, V4.S4
	VADD	V30.S4, V3.S4, V3.S4
	VADD	V30.S4, V4.S4, V4.S4
	VSSHR	$14, V3.S4, V3.S4
	VSSHR	$14, V4.S4, V4.S4
	VUXTL	V0.B8, V7.H8
	VUXTL	V7.H4, V8.S4
	VUXTL2	V7.H8, V9.S4
	VADD	V8.S4, V3.S4, V3.S4
	VADD	V9.S4, V4.S4, V4.S4
	VSQXTUN	V3.S4, V10.H4
	VSQXTUN2	V4.S4, V10.H8
	VUQXTN	V10.H8, V11.B8
	VST1.P	[V11.B8], 8(R0)
	SUBS	$8, R3, R3
	BNE	galoop
gadone:
	RET
