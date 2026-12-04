//go:build arm64 && !purego

#include "textflag.h"

// Kernels of video's copies (bsp_plan.go): the sums of absolute
// differences the shifts are searched by, and the summed-area tables of
// squared differences and of pixels the plan weighs copies by.

// VPFX32 turns the four uint32 lanes of X into their inclusive prefix sums
// (V31 zero, V12 scratch).
#define VPFX32(X) \
	VEXT	$12, X.B16, V31.B16, V12.B16; VADD V12.S4, X.S4, X.S4; \
	VEXT	$8, X.B16, V31.B16, V12.B16; VADD V12.S4, X.S4, X.S4

// VROWADD turns the sixteen uint32 lanes V8-V11 (a row's values in order)
// into the row's running sums from V30 on (V30 then the last), adds the row
// above (R7) and stores them (R8).
#define VROWADD \
	VPFX32(V8); VPFX32(V9); VPFX32(V10); VPFX32(V11); \
	VADD	V30.S4, V8.S4, V8.S4; VDUP V8.S[3], V30.S4; \
	VADD	V30.S4, V9.S4, V9.S4; VDUP V9.S[3], V30.S4; \
	VADD	V30.S4, V10.S4, V10.S4; VDUP V10.S[3], V30.S4; \
	VADD	V30.S4, V11.S4, V11.S4; VDUP V11.S[3], V30.S4; \
	VLD1.P	64(R7), [V24.S4, V25.S4, V26.S4, V27.S4]; \
	VADD	V24.S4, V8.S4, V8.S4; VADD V25.S4, V9.S4, V9.S4; \
	VADD	V26.S4, V10.S4, V10.S4; VADD V27.S4, V11.S4, V11.S4; \
	VST1.P	[V8.S4, V9.S4, V10.S4, V11.S4], 64(R8)

// func sadNEON(a, b *byte, stride, n16, rows int) uint32
// The sum of |a - b| over rows rows of n16*16 bytes, the rows stride
// apart. n16*rows is at most 256: the uint16 lanes do not overflow.
TEXT ·sadNEON(SB), NOSPLIT, $0-44
	MOVD	a+0(FP), R0
	MOVD	b+8(FP), R1
	MOVD	stride+16(FP), R2
	MOVD	n16+24(FP), R3
	MOVD	rows+32(FP), R4
	VEOR	V20.B16, V20.B16, V20.B16
	VEOR	V21.B16, V21.B16, V21.B16
	CBZ	R4, saddone
	CBZ	R3, saddone
sadrow:
	MOVD	R0, R5
	MOVD	R1, R6
	MOVD	R3, R7
sadchunk:
	VLD1.P	16(R5), [V0.B16]
	VLD1.P	16(R6), [V1.B16]
	VUMAX	V0.B16, V1.B16, V2.B16
	VUMIN	V0.B16, V1.B16, V3.B16
	VSUB	V3.B16, V2.B16, V2.B16
	VUADDW	V2.B8, V20.H8, V20.H8
	VUADDW2	V2.B16, V21.H8, V21.H8
	SUBS	$1, R7, R7
	BNE	sadchunk
	ADD	R2, R0, R0
	ADD	R2, R1, R1
	SUBS	$1, R4, R4
	BNE	sadrow
saddone:
	VUADDLV	V20.H8, V22
	VUADDLV	V21.H8, V23
	VMOV	V22.S[0], R8
	VMOV	V23.S[0], R9
	ADD	R9, R8, R8
	MOVW	R8, ret+40(FP)
	RET

// func satSqDiffNEON(src, ref *byte, W int, sat *uint32, rows int)
// sat points at entry (0, 1) of a 65x65 summed-area table (rows of 65
// uint32, 260 bytes): rows rows of 64 pixels, src against ref (both rows W
// apart), their squared differences summed into rows 1... Every sum of a
// tile stays below 2^32 (64*64*255^2).
TEXT ·satSqDiffNEON(SB), NOSPLIT, $0-40
	MOVD	src+0(FP), R0
	MOVD	ref+8(FP), R1
	MOVD	W+16(FP), R2
	MOVD	sat+24(FP), R3
	MOVD	rows+32(FP), R4
	CBZ	R4, sqdone
	VEOR	V31.B16, V31.B16, V31.B16
sqrow:
	MOVD	R0, R5
	MOVD	R1, R6
	MOVD	R3, R7
	ADD	$260, R3, R8
	VEOR	V30.B16, V30.B16, V30.B16
	MOVD	$4, R9
sqchunk:
	VLD1.P	16(R5), [V0.B16]
	VLD1.P	16(R6), [V1.B16]
	VUMAX	V0.B16, V1.B16, V2.B16
	VUMIN	V0.B16, V1.B16, V3.B16
	VSUB	V3.B16, V2.B16, V2.B16
	VUMULL	V2.B8, V2.B8, V4.H8
	VUMULL2	V2.B16, V2.B16, V5.H8
	VUXTL	V4.H4, V8.S4
	VUXTL2	V4.H8, V9.S4
	VUXTL	V5.H4, V10.S4
	VUXTL2	V5.H8, V11.S4
	VROWADD
	SUBS	$1, R9, R9
	BNE	sqchunk
	ADD	R2, R0, R0
	ADD	R2, R1, R1
	ADD	$260, R3, R3
	SUBS	$1, R4, R4
	BNE	sqrow
sqdone:
	RET

// func satSumNEON(src *byte, W int, sat *uint32, rows int)
// As satSqDiffNEON, the pixels of src themselves summed.
TEXT ·satSumNEON(SB), NOSPLIT, $0-32
	MOVD	src+0(FP), R0
	MOVD	W+8(FP), R2
	MOVD	sat+16(FP), R3
	MOVD	rows+24(FP), R4
	CBZ	R4, sumdone
	VEOR	V31.B16, V31.B16, V31.B16
sumrow:
	MOVD	R0, R5
	MOVD	R3, R7
	ADD	$260, R3, R8
	VEOR	V30.B16, V30.B16, V30.B16
	MOVD	$4, R9
sumchunk:
	VLD1.P	16(R5), [V0.B16]
	VUXTL	V0.B8, V4.H8
	VUXTL2	V0.B16, V5.H8
	VUXTL	V4.H4, V8.S4
	VUXTL2	V4.H8, V9.S4
	VUXTL	V5.H4, V10.S4
	VUXTL2	V5.H8, V11.S4
	VROWADD
	SUBS	$1, R9, R9
	BNE	sumchunk
	ADD	R2, R0, R0
	ADD	$260, R3, R3
	SUBS	$1, R4, R4
	BNE	sumrow
sumdone:
	RET

// func sadOffNEON(a, b *byte, stride, n16, rows, off int) uint32
// The sum of |a - (b + off)| (b + off clamped to 0-255, off within
// -255..255) over rows rows of n16*16 bytes, stride apart; n16*rows at most
// 256. The clamped add as min/max: b + min(off, 255 - b), or
// max(b, -off) + off.
TEXT ·sadOffNEON(SB), NOSPLIT, $0-52
	MOVD	a+0(FP), R0
	MOVD	b+8(FP), R1
	MOVD	stride+16(FP), R2
	MOVD	n16+24(FP), R3
	MOVD	rows+32(FP), R4
	MOVD	off+40(FP), R10
	VEOR	V20.B16, V20.B16, V20.B16
	VEOR	V21.B16, V21.B16, V21.B16
	MOVD	$255, R11
	VDUP	R11, V6.B16 // all ones
	CBZ	R4, sodone
	CBZ	R3, sodone
	TBNZ	$63, R10, soneg
	VDUP	R10, V5.B16
sorow:
	MOVD	R0, R5
	MOVD	R1, R6
	MOVD	R3, R7
sochunk:
	VLD1.P	16(R5), [V0.B16]
	VLD1.P	16(R6), [V1.B16]
	VEOR	V6.B16, V1.B16, V4.B16 // 255 - b
	VUMIN	V5.B16, V4.B16, V4.B16
	VADD	V4.B16, V1.B16, V1.B16
	VUMAX	V0.B16, V1.B16, V2.B16
	VUMIN	V0.B16, V1.B16, V3.B16
	VSUB	V3.B16, V2.B16, V2.B16
	VUADDW	V2.B8, V20.H8, V20.H8
	VUADDW2	V2.B16, V21.H8, V21.H8
	SUBS	$1, R7, R7
	BNE	sochunk
	ADD	R2, R0, R0
	ADD	R2, R1, R1
	SUBS	$1, R4, R4
	BNE	sorow
	B	sodone
soneg:
	NEG	R10, R10
	VDUP	R10, V5.B16
sonrow:
	MOVD	R0, R5
	MOVD	R1, R6
	MOVD	R3, R7
sonchunk:
	VLD1.P	16(R5), [V0.B16]
	VLD1.P	16(R6), [V1.B16]
	VUMAX	V5.B16, V1.B16, V1.B16
	VSUB	V5.B16, V1.B16, V1.B16
	VUMAX	V0.B16, V1.B16, V2.B16
	VUMIN	V0.B16, V1.B16, V3.B16
	VSUB	V3.B16, V2.B16, V2.B16
	VUADDW	V2.B8, V20.H8, V20.H8
	VUADDW2	V2.B16, V21.H8, V21.H8
	SUBS	$1, R7, R7
	BNE	sonchunk
	ADD	R2, R0, R0
	ADD	R2, R1, R1
	SUBS	$1, R4, R4
	BNE	sonrow
sodone:
	VUADDLV	V20.H8, V22
	VUADDLV	V21.H8, V23
	VMOV	V22.S[0], R8
	VMOV	V23.S[0], R9
	ADD	R9, R8, R8
	MOVW	R8, ret+48(FP)
	RET

// func sumNEON(a *byte, stride, n16, rows int) uint32
// The sum of the bytes of rows rows of n16*16 bytes, stride apart; n16*rows
// at most 256.
TEXT ·sumNEON(SB), NOSPLIT, $0-36
	MOVD	a+0(FP), R0
	MOVD	stride+8(FP), R2
	MOVD	n16+16(FP), R3
	MOVD	rows+24(FP), R4
	VEOR	V20.B16, V20.B16, V20.B16
	VEOR	V21.B16, V21.B16, V21.B16
	CBZ	R4, sumdone
	CBZ	R3, sumdone
sumrow:
	MOVD	R0, R5
	MOVD	R3, R7
sumchunk:
	VLD1.P	16(R5), [V0.B16]
	VUADDW	V0.B8, V20.H8, V20.H8
	VUADDW2	V0.B16, V21.H8, V21.H8
	SUBS	$1, R7, R7
	BNE	sumchunk
	ADD	R2, R0, R0
	SUBS	$1, R4, R4
	BNE	sumrow
sumdone:
	VUADDLV	V20.H8, V22
	VUADDLV	V21.H8, V23
	VMOV	V22.S[0], R8
	VMOV	V23.S[0], R9
	ADD	R9, R8, R8
	MOVW	R8, ret+32(FP)
	RET

// func tap6NEON(dst, a, b, c, d, e, f *byte, n16 int)
// 16 pixels a round: (a+f) + 5*(4*(c+d) - (b+e)), rounded by 32, clamped.
TEXT ·tap6NEON(SB), NOSPLIT, $0-64
	MOVD	dst+0(FP), R0
	MOVD	a+8(FP), R1
	MOVD	b+16(FP), R2
	MOVD	c+24(FP), R3
	MOVD	d+32(FP), R4
	MOVD	e+40(FP), R5
	MOVD	f+48(FP), R6
	MOVD	n16+56(FP), R7
tap6loop:
	VLD1.P	16(R1), [V0.B16]
	VLD1.P	16(R2), [V1.B16]
	VLD1.P	16(R3), [V2.B16]
	VLD1.P	16(R4), [V3.B16]
	VLD1.P	16(R5), [V4.B16]
	VLD1.P	16(R6), [V5.B16]
	VUXTL	V0.B8, V6.H8
	VUXTL	V5.B8, V7.H8
	VADD	V7.H8, V6.H8, V6.H8 // a+f
	VUXTL	V2.B8, V7.H8
	VUXTL	V3.B8, V8.H8
	VADD	V8.H8, V7.H8, V7.H8
	VSHL	$2, V7.H8, V7.H8 // 4(c+d)
	VUXTL	V1.B8, V8.H8
	VSUB	V8.H8, V7.H8, V7.H8
	VUXTL	V4.B8, V8.H8
	VSUB	V8.H8, V7.H8, V7.H8
	VSHL	$2, V7.H8, V8.H8
	VADD	V8.H8, V7.H8, V7.H8
	VADD	V7.H8, V6.H8, V6.H8
	WORD	$0x2F0B8CC9 // SQRSHRUN V9.8B, V6.8H, #5
	VUXTL2	V0.B16, V6.H8
	VUXTL2	V5.B16, V7.H8
	VADD	V7.H8, V6.H8, V6.H8
	VUXTL2	V2.B16, V7.H8
	VUXTL2	V3.B16, V8.H8
	VADD	V8.H8, V7.H8, V7.H8
	VSHL	$2, V7.H8, V7.H8
	VUXTL2	V1.B16, V8.H8
	VSUB	V8.H8, V7.H8, V7.H8
	VUXTL2	V4.B16, V8.H8
	VSUB	V8.H8, V7.H8, V7.H8
	VSHL	$2, V7.H8, V8.H8
	VADD	V8.H8, V7.H8, V7.H8
	VADD	V7.H8, V6.H8, V6.H8
	WORD	$0x6F0B8CC9 // SQRSHRUN2 V9.16B, V6.8H, #5
	VST1.P	[V9.B16], 16(R0)
	SUBS	$1, R7, R7
	BNE	tap6loop
	RET

// func avgNEON(dst, a, b *byte, n16 int)
TEXT ·avgNEON(SB), NOSPLIT, $0-32
	MOVD	dst+0(FP), R0
	MOVD	a+8(FP), R1
	MOVD	b+16(FP), R2
	MOVD	n16+24(FP), R3
avgloop:
	VLD1.P	16(R1), [V0.B16]
	VLD1.P	16(R2), [V1.B16]
	WORD	$0x6E211400 // URHADD V0.16B, V0.16B, V1.16B
	VST1.P	[V0.B16], 16(R0)
	SUBS	$1, R3, R3
	BNE	avgloop
	RET

// func sad8NEON(a, b *byte, sa, sb, rows int) uint32
// The sum of |a - b| over rows rows of 8 bytes, a's rows sa apart, b's sb.
// rows is at most 256: the uint16 lanes do not overflow.
TEXT ·sad8NEON(SB), NOSPLIT, $0-44
	MOVD	a+0(FP), R0
	MOVD	b+8(FP), R1
	MOVD	sa+16(FP), R2
	MOVD	sb+24(FP), R3
	MOVD	rows+32(FP), R4
	VEOR	V20.B16, V20.B16, V20.B16
	CBZ	R4, sad8done
sad8row:
	VLD1	(R0), [V0.B8]
	VLD1	(R1), [V1.B8]
	VUMAX	V0.B8, V1.B8, V2.B8
	VUMIN	V0.B8, V1.B8, V3.B8
	VSUB	V3.B8, V2.B8, V2.B8
	VUADDW	V2.B8, V20.H8, V20.H8
	ADD	R2, R0, R0
	ADD	R3, R1, R1
	SUBS	$1, R4, R4
	BNE	sad8row
sad8done:
	VUADDLV	V20.H8, V22
	VMOV	V22.S[0], R8
	MOVW	R8, ret+40(FP)
	RET
