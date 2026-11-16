//go:build arm64 && !purego

#include "textflag.h"

// Go's operand order: OP Vm, Vn, Vd is Vd = Vn OP Vm.

// func guidedFitRowNEON(acc, add, sub *int32, invCols *float32, invRows, eps float32, ab *float32, w, n int)
TEXT ·guidedFitRowNEON(SB), NOSPLIT, $0-64
	MOVD	acc+0(FP), R0
	MOVD	add+8(FP), R1
	MOVD	sub+16(FP), R2
	MOVD	invCols+24(FP), R3
	FMOVS	invRows+32(FP), F30
	FMOVS	eps+36(FP), F31
	MOVD	ab+40(FP), R4
	MOVD	w+48(FP), R5
	MOVD	n+56(FP), R6
	CBZ	R6, fitdone
	LSL	$2, R5, R5
	VDUP	V30.S[0], V30.S4
	VDUP	V31.S[0], V31.S4
	FMOVS	$1.0, F29
	VDUP	V29.S[0], V29.S4
	// The six planes of acc, add and sub, the four of ab.
	MOVD	R0, R7
	ADD	R5, R7, R8
	ADD	R5, R8, R9
	ADD	R5, R9, R10
	ADD	R5, R10, R11
	ADD	R5, R11, R12
	MOVD	R1, R13
	ADD	R5, R13, R14
	ADD	R5, R14, R15
	ADD	R5, R15, R16
	ADD	R5, R16, R17
	ADD	R5, R17, R19
	MOVD	R2, R20
	ADD	R5, R20, R21
	ADD	R5, R21, R22
	ADD	R5, R22, R23
	ADD	R5, R23, R24
	ADD	R5, R24, R25
	MOVD	R4, R0
	ADD	R5, R0, R1
	ADD	R5, R1, R2
	ADD	R5, R2, R4

fitloop:
	VLD1.P	16(R3), [V0.S4]
	VFMUL	V30.S4, V0.S4, V0.S4 // inv

	VLD1	(R7), [V1.S4]
	VLD1.P	16(R13), [V20.S4]
	VLD1.P	16(R20), [V21.S4]
	VADD	V20.S4, V1.S4, V1.S4
	VSUB	V21.S4, V1.S4, V1.S4
	VST1.P	[V1.S4], 16(R7)

	VLD1	(R8), [V2.S4]
	VLD1.P	16(R14), [V20.S4]
	VLD1.P	16(R21), [V21.S4]
	VADD	V20.S4, V2.S4, V2.S4
	VSUB	V21.S4, V2.S4, V2.S4
	VST1.P	[V2.S4], 16(R8)

	VLD1	(R9), [V3.S4]
	VLD1.P	16(R15), [V20.S4]
	VLD1.P	16(R22), [V21.S4]
	VADD	V20.S4, V3.S4, V3.S4
	VSUB	V21.S4, V3.S4, V3.S4
	VST1.P	[V3.S4], 16(R9)

	VLD1	(R10), [V4.S4]
	VLD1.P	16(R16), [V20.S4]
	VLD1.P	16(R23), [V21.S4]
	VADD	V20.S4, V4.S4, V4.S4
	VSUB	V21.S4, V4.S4, V4.S4
	VST1.P	[V4.S4], 16(R10)

	VLD1	(R11), [V5.S4]
	VLD1.P	16(R17), [V20.S4]
	VLD1.P	16(R24), [V21.S4]
	VADD	V20.S4, V5.S4, V5.S4
	VSUB	V21.S4, V5.S4, V5.S4
	VST1.P	[V5.S4], 16(R11)

	VLD1	(R12), [V6.S4]
	VLD1.P	16(R19), [V20.S4]
	VLD1.P	16(R25), [V21.S4]
	VADD	V20.S4, V6.S4, V6.S4
	VSUB	V21.S4, V6.S4, V6.S4
	VST1.P	[V6.S4], 16(R12)

	VSCVTF	V1.S4, V1.S4
	VSCVTF	V2.S4, V2.S4
	VSCVTF	V3.S4, V3.S4
	VSCVTF	V4.S4, V4.S4
	VSCVTF	V5.S4, V5.S4
	VSCVTF	V6.S4, V6.S4

	VFMUL	V0.S4, V1.S4, V1.S4 // mI
	VFMUL	V0.S4, V2.S4, V2.S4 // mII
	VFMUL	V1.S4, V1.S4, V7.S4 // mI·mI
	VFSUB	V7.S4, V2.S4, V7.S4 // mII - mI·mI
	VFADD	V31.S4, V7.S4, V7.S4 // + eps
	VFDIV	V7.S4, V29.S4, V7.S4 // iv = 1 / that

	VFMUL	V0.S4, V3.S4, V3.S4 // mP (Cb)
	VFMUL	V0.S4, V5.S4, V5.S4 // mIP
	VFMUL	V3.S4, V1.S4, V8.S4 // mI·mP
	VFSUB	V8.S4, V5.S4, V8.S4 // mIP - mI·mP
	VFMUL	V7.S4, V8.S4, V8.S4 // a
	VFMUL	V1.S4, V8.S4, V9.S4 // a·mI
	VFSUB	V9.S4, V3.S4, V9.S4 // b = mP - a·mI
	VST1.P	[V8.S4], 16(R0)
	VST1.P	[V9.S4], 16(R1)

	VFMUL	V0.S4, V4.S4, V4.S4 // mP (Cr)
	VFMUL	V0.S4, V6.S4, V6.S4 // mIP
	VFMUL	V4.S4, V1.S4, V10.S4
	VFSUB	V10.S4, V6.S4, V10.S4
	VFMUL	V7.S4, V10.S4, V10.S4
	VFMUL	V1.S4, V10.S4, V11.S4
	VFSUB	V11.S4, V4.S4, V11.S4
	VST1.P	[V10.S4], 16(R2)
	VST1.P	[V11.S4], 16(R4)

	SUBS	$4, R6, R6
	BNE	fitloop
fitdone:
	RET

// func guidedApplyRowNEON(facc, add, sub, invCols *float32, invRows float32, pix, cb, cr *byte, w, n int)
TEXT ·guidedApplyRowNEON(SB), NOSPLIT, $0-80
	MOVD	facc+0(FP), R0
	MOVD	add+8(FP), R1
	MOVD	sub+16(FP), R2
	MOVD	invCols+24(FP), R3
	FMOVS	invRows+32(FP), F30
	MOVD	pix+40(FP), R4
	MOVD	cb+48(FP), R20
	MOVD	cr+56(FP), R21
	MOVD	w+64(FP), R5
	MOVD	n+72(FP), R6
	CBZ	R6, applydone
	LSL	$2, R5, R5
	VDUP	V30.S[0], V30.S4
	FMOVS	$0.5, F29
	VDUP	V29.S[0], V29.S4
	MOVW	$255, R22
	VDUP	R22, V28.S4 // the luma mask and the clamp
	VEOR	V26.B16, V26.B16, V26.B16
	MOVD	R0, R7
	ADD	R5, R7, R8
	ADD	R5, R8, R9
	ADD	R5, R9, R10
	MOVD	R1, R11
	ADD	R5, R11, R12
	ADD	R5, R12, R13
	ADD	R5, R13, R14
	MOVD	R2, R15
	ADD	R5, R15, R16
	ADD	R5, R16, R17
	ADD	R5, R17, R19

applyloop:
	VLD1.P	16(R3), [V0.S4]
	VFMUL	V30.S4, V0.S4, V0.S4 // inv

	VLD1	(R7), [V1.S4]
	VLD1.P	16(R11), [V20.S4]
	VLD1.P	16(R15), [V21.S4]
	VFADD	V20.S4, V1.S4, V1.S4
	VFSUB	V21.S4, V1.S4, V1.S4
	VST1.P	[V1.S4], 16(R7)

	VLD1	(R8), [V2.S4]
	VLD1.P	16(R12), [V20.S4]
	VLD1.P	16(R16), [V21.S4]
	VFADD	V20.S4, V2.S4, V2.S4
	VFSUB	V21.S4, V2.S4, V2.S4
	VST1.P	[V2.S4], 16(R8)

	VLD1	(R9), [V3.S4]
	VLD1.P	16(R13), [V20.S4]
	VLD1.P	16(R17), [V21.S4]
	VFADD	V20.S4, V3.S4, V3.S4
	VFSUB	V21.S4, V3.S4, V3.S4
	VST1.P	[V3.S4], 16(R9)

	VLD1	(R10), [V4.S4]
	VLD1.P	16(R14), [V20.S4]
	VLD1.P	16(R19), [V21.S4]
	VFADD	V20.S4, V4.S4, V4.S4
	VFSUB	V21.S4, V4.S4, V4.S4
	VST1.P	[V4.S4], 16(R10)

	VLD1.P	16(R4), [V5.S4] // four pixels
	VAND	V28.B16, V5.B16, V5.B16 // their luma
	VSCVTF	V5.S4, V5.S4

	VFMUL	V0.S4, V1.S4, V6.S4
	VFMUL	V5.S4, V6.S4, V6.S4
	VFMUL	V0.S4, V2.S4, V7.S4
	VFADD	V7.S4, V6.S4, V6.S4
	VFADD	V29.S4, V6.S4, V6.S4
	VFCVTZS	V6.S4, V6.S4
	VSMAX	V26.S4, V6.S4, V6.S4
	VSMIN	V28.S4, V6.S4, V6.S4
	VXTN	V6.S4, V6.H4
	VXTN	V6.H8, V6.B8
	VMOV	V6.S[0], R22
	MOVW.P	R22, 4(R20)

	VFMUL	V0.S4, V3.S4, V6.S4
	VFMUL	V5.S4, V6.S4, V6.S4
	VFMUL	V0.S4, V4.S4, V7.S4
	VFADD	V7.S4, V6.S4, V6.S4
	VFADD	V29.S4, V6.S4, V6.S4
	VFCVTZS	V6.S4, V6.S4
	VSMAX	V26.S4, V6.S4, V6.S4
	VSMIN	V28.S4, V6.S4, V6.S4
	VXTN	V6.S4, V6.H4
	VXTN	V6.H8, V6.B8
	VMOV	V6.S[0], R22
	MOVW.P	R22, 4(R21)

	SUBS	$4, R6, R6
	BNE	applyloop
applydone:
	RET

// func guidedMomentsRowNEON(pix *byte, mom *int32, stride, n int)
// mom points at plane 0's first value; planes are stride int32 apart.
TEXT ·guidedMomentsRowNEON(SB), NOSPLIT, $0-32
	MOVD	pix+0(FP), R0
	MOVD	mom+8(FP), R1
	MOVD	stride+16(FP), R2
	MOVD	n+24(FP), R3
	CBZ	R3, momdone
	LSL	$2, R2, R2
	ADD	R2, R1, R4
	ADD	R2, R4, R5
	ADD	R2, R5, R6
	ADD	R2, R6, R7
	ADD	R2, R7, R8
	MOVW	$255, R9
	VDUP	R9, V31.S4
momloop:
	VLD1.P	16(R0), [V0.S4] // four pixels
	VAND	V31.B16, V0.B16, V1.B16 // luma
	VUSHR	$8, V0.S4, V2.S4
	VAND	V31.B16, V2.B16, V2.B16 // Cb
	VUSHR	$16, V0.S4, V3.S4
	VAND	V31.B16, V3.B16, V3.B16 // Cr
	VMUL	V1.S4, V1.S4, V4.S4
	VMUL	V2.S4, V1.S4, V5.S4
	VMUL	V3.S4, V1.S4, V6.S4
	VST1.P	[V1.S4], 16(R1)
	VST1.P	[V4.S4], 16(R4)
	VST1.P	[V2.S4], 16(R5)
	VST1.P	[V3.S4], 16(R6)
	VST1.P	[V5.S4], 16(R7)
	VST1.P	[V6.S4], 16(R8)
	SUBS	$4, R3, R3
	BNE	momloop
momdone:
	RET

// func boxSum7I32NEON(src, dst *int32, n int): dst[x] = src[x]+...+src[x+6].
TEXT ·boxSum7I32NEON(SB), NOSPLIT, $0-24
	MOVD	src+0(FP), R0
	MOVD	dst+8(FP), R1
	MOVD	n+16(FP), R2
	CBZ	R2, bsidone
	CMP	$4, R2
	BEQ	bsiloop
	// Keep overlapping source vectors in registers. After the prologue
	// each four outputs need one new load instead of seven. Leave the
	// last four to the bounded tail: src has only n+6 elements.
	// Adjacent integer pairs can be regrouped exactly; float sums cannot.
	VLD1.P	32(R0), [V16.S4, V17.S4]
	VEXT	$4, V17.B16, V16.B16, V1.B16
	VADD	V1.S4, V16.S4, V19.S4 // adjacent pairs x..x+4
bsicached:
	VLD1.P	16(R0), [V18.S4]
	VEXT	$4, V18.B16, V17.B16, V1.B16
	VADD	V1.S4, V17.S4, V20.S4 // adjacent pairs x+4..x+8
	VEXT	$8, V20.B16, V19.B16, V2.B16
	VADD	V2.S4, V19.S4, V3.S4 // four-term sums
	VEXT	$8, V18.B16, V17.B16, V4.B16
	VADD	V4.S4, V20.S4, V5.S4 // next three terms
	VADD	V5.S4, V3.S4, V0.S4
	VST1.P	[V0.S4], 16(R1)
	VMOV	V20.B16, V19.B16
	VMOV	V18.B16, V17.B16
	SUB	$4, R2, R2
	CMP	$4, R2
	BGT	bsicached
	SUB	$32, R0, R0
bsiloop:
	ADD	$4, R0, R3
	ADD	$8, R0, R4
	ADD	$12, R0, R5
	ADD	$16, R0, R6
	ADD	$20, R0, R7
	ADD	$24, R0, R8
	VLD1	(R0), [V0.S4]
	VLD1	(R3), [V1.S4]
	VLD1	(R4), [V2.S4]
	VLD1	(R5), [V3.S4]
	VLD1	(R6), [V4.S4]
	VLD1	(R7), [V5.S4]
	VLD1	(R8), [V6.S4]
	VADD	V1.S4, V0.S4, V0.S4
	VADD	V2.S4, V0.S4, V0.S4
	VADD	V3.S4, V0.S4, V0.S4
	VADD	V4.S4, V0.S4, V0.S4
	VADD	V5.S4, V0.S4, V0.S4
	VADD	V6.S4, V0.S4, V0.S4
	VST1.P	[V0.S4], 16(R1)
	ADD	$16, R0, R0
	SUBS	$4, R2, R2
	BNE	bsiloop
bsidone:
	RET

// func boxSum7F32NEON(src, dst *float32, n int): dst[x] = src[x]+...+src[x+6],
// added left to right.
TEXT ·boxSum7F32NEON(SB), NOSPLIT, $0-24
	MOVD	src+0(FP), R0
	MOVD	dst+8(FP), R1
	MOVD	n+16(FP), R2
	CBZ	R2, bsfdone
bsfloop:
	ADD	$4, R0, R3
	ADD	$8, R0, R4
	ADD	$12, R0, R5
	ADD	$16, R0, R6
	ADD	$20, R0, R7
	ADD	$24, R0, R8
	VLD1	(R0), [V0.S4]
	VLD1	(R3), [V1.S4]
	VLD1	(R4), [V2.S4]
	VLD1	(R5), [V3.S4]
	VLD1	(R6), [V4.S4]
	VLD1	(R7), [V5.S4]
	VLD1	(R8), [V6.S4]
	VFADD	V1.S4, V0.S4, V0.S4
	VFADD	V2.S4, V0.S4, V0.S4
	VFADD	V3.S4, V0.S4, V0.S4
	VFADD	V4.S4, V0.S4, V0.S4
	VFADD	V5.S4, V0.S4, V0.S4
	VFADD	V6.S4, V0.S4, V0.S4
	VST1.P	[V0.S4], 16(R1)
	ADD	$16, R0, R0
	SUBS	$4, R2, R2
	BNE	bsfloop
bsfdone:
	RET
