//go:build amd64 && !purego

#include "textflag.h"

// Go's operand order: OP src, dst is dst = dst OP src.

// func guidedFitRowSSE(acc, add, sub *int32, invCols *float32, invRows, eps float32, ab *float32, w, n int)
TEXT ·guidedFitRowSSE(SB), NOSPLIT, $0-64
	MOVQ	acc+0(FP), AX
	MOVQ	add+8(FP), BX
	MOVQ	sub+16(FP), CX
	MOVQ	invCols+24(FP), DX
	MOVSS	invRows+32(FP), X14
	SHUFPS	$0, X14, X14
	MOVSS	eps+36(FP), X15
	SHUFPS	$0, X15, X15
	MOVQ	ab+40(FP), DI
	MOVQ	w+48(FP), R8
	MOVQ	n+56(FP), SI
	TESTQ	SI, SI
	JZ	fitdone
	SHLQ	$2, R8 // plane stride in bytes
	LEAQ	(R8)(R8*1), R9  // 2
	LEAQ	(R9)(R8*1), R10 // 3
	LEAQ	(R9)(R9*1), R11 // 4
	LEAQ	(R10)(R9*1), R12 // 5
fitloop:
	MOVUPS	(DX), X0
	MULPS	X14, X0 // inv

	MOVOU	(AX), X1
	MOVOU	(BX), X8
	PADDL	X8, X1
	MOVOU	(CX), X8
	PSUBL	X8, X1
	MOVOU	X1, (AX)
	MOVOU	(AX)(R8*1), X2
	MOVOU	(BX)(R8*1), X8
	PADDL	X8, X2
	MOVOU	(CX)(R8*1), X8
	PSUBL	X8, X2
	MOVOU	X2, (AX)(R8*1)
	MOVOU	(AX)(R9*1), X3
	MOVOU	(BX)(R9*1), X8
	PADDL	X8, X3
	MOVOU	(CX)(R9*1), X8
	PSUBL	X8, X3
	MOVOU	X3, (AX)(R9*1)
	MOVOU	(AX)(R10*1), X4
	MOVOU	(BX)(R10*1), X8
	PADDL	X8, X4
	MOVOU	(CX)(R10*1), X8
	PSUBL	X8, X4
	MOVOU	X4, (AX)(R10*1)
	MOVOU	(AX)(R11*1), X5
	MOVOU	(BX)(R11*1), X8
	PADDL	X8, X5
	MOVOU	(CX)(R11*1), X8
	PSUBL	X8, X5
	MOVOU	X5, (AX)(R11*1)
	MOVOU	(AX)(R12*1), X6
	MOVOU	(BX)(R12*1), X8
	PADDL	X8, X6
	MOVOU	(CX)(R12*1), X8
	PSUBL	X8, X6
	MOVOU	X6, (AX)(R12*1)

	CVTPL2PS	X1, X1
	CVTPL2PS	X2, X2
	CVTPL2PS	X3, X3
	CVTPL2PS	X4, X4
	CVTPL2PS	X5, X5
	CVTPL2PS	X6, X6
	MULPS	X0, X1 // mI
	MULPS	X0, X2 // mII
	MOVAPS	X1, X7
	MULPS	X1, X7 // mI·mI
	SUBPS	X7, X2 // mII - mI·mI
	ADDPS	X15, X2 // + eps
	MOVSS	$1.0, X7
	SHUFPS	$0, X7, X7
	DIVPS	X2, X7 // iv

	MULPS	X0, X3 // mP (Cb)
	MULPS	X0, X5 // mIP
	MOVAPS	X1, X8
	MULPS	X3, X8 // mI·mP
	SUBPS	X8, X5 // mIP - mI·mP
	MULPS	X7, X5 // a
	MOVAPS	X5, X9
	MULPS	X1, X9 // a·mI
	SUBPS	X9, X3 // b = mP - a·mI
	MOVUPS	X5, (DI)
	MOVUPS	X3, (DI)(R8*1)

	MULPS	X0, X4 // mP (Cr)
	MULPS	X0, X6 // mIP
	MOVAPS	X1, X8
	MULPS	X4, X8
	SUBPS	X8, X6
	MULPS	X7, X6
	MOVAPS	X6, X9
	MULPS	X1, X9
	SUBPS	X9, X4
	MOVUPS	X6, (DI)(R9*1)
	MOVUPS	X4, (DI)(R10*1)

	ADDQ	$16, AX
	ADDQ	$16, BX
	ADDQ	$16, CX
	ADDQ	$16, DX
	ADDQ	$16, DI
	SUBQ	$4, SI
	JNZ	fitloop
fitdone:
	RET

// func guidedApplyRowSSE(facc, add, sub, invCols *float32, invRows float32, pix, cb, cr *byte, w, n int)
TEXT ·guidedApplyRowSSE(SB), NOSPLIT, $0-80
	MOVQ	facc+0(FP), AX
	MOVQ	add+8(FP), BX
	MOVQ	sub+16(FP), CX
	MOVQ	invCols+24(FP), DX
	MOVSS	invRows+32(FP), X14
	SHUFPS	$0, X14, X14
	MOVQ	pix+40(FP), SI
	MOVQ	cb+48(FP), DI
	MOVQ	cr+56(FP), R13
	MOVQ	w+64(FP), R8
	MOVQ	n+72(FP), R14
	TESTQ	R14, R14
	JZ	applydone
	SHLQ	$2, R8
	LEAQ	(R8)(R8*1), R9
	LEAQ	(R9)(R8*1), R10
	MOVSS	$0.5, X13
	SHUFPS	$0, X13, X13
	MOVL	$255, R15
	MOVQ	R15, X12
	PSHUFL	$0, X12, X12 // the luma mask
applyloop:
	MOVUPS	(DX), X0
	MULPS	X14, X0 // inv

	MOVUPS	(AX), X1
	MOVUPS	(BX), X8
	ADDPS	X8, X1
	MOVUPS	(CX), X8
	SUBPS	X8, X1
	MOVUPS	X1, (AX)
	MOVUPS	(AX)(R8*1), X2
	MOVUPS	(BX)(R8*1), X8
	ADDPS	X8, X2
	MOVUPS	(CX)(R8*1), X8
	SUBPS	X8, X2
	MOVUPS	X2, (AX)(R8*1)
	MOVUPS	(AX)(R9*1), X3
	MOVUPS	(BX)(R9*1), X8
	ADDPS	X8, X3
	MOVUPS	(CX)(R9*1), X8
	SUBPS	X8, X3
	MOVUPS	X3, (AX)(R9*1)
	MOVUPS	(AX)(R10*1), X4
	MOVUPS	(BX)(R10*1), X8
	ADDPS	X8, X4
	MOVUPS	(CX)(R10*1), X8
	SUBPS	X8, X4
	MOVUPS	X4, (AX)(R10*1)

	MOVOU	(SI), X5 // four pixels
	PAND	X12, X5 // their luma
	CVTPL2PS	X5, X5

	MOVAPS	X1, X6
	MULPS	X0, X6
	MULPS	X5, X6
	MOVAPS	X2, X7
	MULPS	X0, X7
	ADDPS	X7, X6
	ADDPS	X13, X6
	CVTTPS2PL	X6, X6
	PACKSSLW	X6, X6
	PACKUSWB	X6, X6
	MOVL	X6, R15
	MOVL	R15, (DI)

	MOVAPS	X3, X6
	MULPS	X0, X6
	MULPS	X5, X6
	MOVAPS	X4, X7
	MULPS	X0, X7
	ADDPS	X7, X6
	ADDPS	X13, X6
	CVTTPS2PL	X6, X6
	PACKSSLW	X6, X6
	PACKUSWB	X6, X6
	MOVL	X6, R15
	MOVL	R15, (R13)

	ADDQ	$16, AX
	ADDQ	$16, BX
	ADDQ	$16, CX
	ADDQ	$16, DX
	ADDQ	$16, SI
	ADDQ	$4, DI
	ADDQ	$4, R13
	SUBQ	$4, R14
	JNZ	applyloop
applydone:
	RET

// func guidedMomentsRowSSE(pix *byte, mom *int32, stride, n int)
TEXT ·guidedMomentsRowSSE(SB), NOSPLIT, $0-32
	MOVQ	pix+0(FP), SI
	MOVQ	mom+8(FP), DI
	MOVQ	stride+16(FP), R8
	MOVQ	n+24(FP), CX
	TESTQ	CX, CX
	JZ	momdone
	SHLQ	$2, R8
	LEAQ	(R8)(R8*1), R9
	LEAQ	(R9)(R8*1), R10
	LEAQ	(R9)(R9*1), R11
	LEAQ	(R10)(R9*1), R12
	MOVL	$255, AX
	MOVQ	AX, X15
	PSHUFL	$0, X15, X15
momloop:
	MOVOU	(SI), X0
	MOVOA	X0, X1
	PAND	X15, X1 // luma
	MOVOA	X0, X2
	PSRLL	$8, X2
	PAND	X15, X2 // Cb
	MOVOA	X0, X3
	PSRLL	$16, X3
	PAND	X15, X3 // Cr
	// Products below 65536 in the low halves: 16-bit multiplies suffice.
	MOVOA	X1, X4
	PMULLW	X1, X4 // luma²
	MOVOA	X1, X5
	PMULLW	X2, X5 // luma·Cb
	MOVOA	X1, X6
	PMULLW	X3, X6 // luma·Cr
	MOVOU	X1, (DI)
	MOVOU	X4, (DI)(R8*1)
	MOVOU	X2, (DI)(R9*1)
	MOVOU	X3, (DI)(R10*1)
	MOVOU	X5, (DI)(R11*1)
	MOVOU	X6, (DI)(R12*1)
	ADDQ	$16, SI
	ADDQ	$16, DI
	SUBQ	$4, CX
	JNZ	momloop
momdone:
	RET

// func boxSum7I32SSE(src, dst *int32, n int): dst[x] = src[x]+...+src[x+6].
TEXT ·boxSum7I32SSE(SB), NOSPLIT, $0-24
	MOVQ	src+0(FP), SI
	MOVQ	dst+8(FP), DI
	MOVQ	n+16(FP), CX
	TESTQ	CX, CX
	JZ	bsidone
bsiloop:
	MOVOU	(SI), X0
	MOVOU	4(SI), X1
	PADDL	X1, X0
	MOVOU	8(SI), X1
	PADDL	X1, X0
	MOVOU	12(SI), X1
	PADDL	X1, X0
	MOVOU	16(SI), X1
	PADDL	X1, X0
	MOVOU	20(SI), X1
	PADDL	X1, X0
	MOVOU	24(SI), X1
	PADDL	X1, X0
	MOVOU	X0, (DI)
	ADDQ	$16, SI
	ADDQ	$16, DI
	SUBQ	$4, CX
	JNZ	bsiloop
bsidone:
	RET

// func boxSum7F32SSE(src, dst *float32, n int): dst[x] = src[x]+...+src[x+6],
// added left to right.
TEXT ·boxSum7F32SSE(SB), NOSPLIT, $0-24
	MOVQ	src+0(FP), SI
	MOVQ	dst+8(FP), DI
	MOVQ	n+16(FP), CX
	TESTQ	CX, CX
	JZ	bsfdone
bsfloop:
	MOVUPS	(SI), X0
	MOVUPS	4(SI), X1
	ADDPS	X1, X0
	MOVUPS	8(SI), X1
	ADDPS	X1, X0
	MOVUPS	12(SI), X1
	ADDPS	X1, X0
	MOVUPS	16(SI), X1
	ADDPS	X1, X0
	MOVUPS	20(SI), X1
	ADDPS	X1, X0
	MOVUPS	24(SI), X1
	ADDPS	X1, X0
	MOVUPS	X0, (DI)
	ADDQ	$16, SI
	ADDQ	$16, DI
	SUBQ	$4, CX
	JNZ	bsfloop
bsfdone:
	RET
