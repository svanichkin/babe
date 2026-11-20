//go:build amd64 && !purego

#include "textflag.h"

// SEXT sign-extends the low (PUNPCKLBW) or high (PUNPCKHBW) eight bytes of
// X into the int16 lanes of D: each byte doubled, shifted back down.
#define SEXTLO(X, D) MOVOA X, D; PUNPCKLBW D, D; PSRAW $8, D
#define SEXTHI(X, D) MOVOA X, D; PUNPCKHBW D, D; PSRAW $8, D

// func hiddenSSE(input *int8, weights *int8, bias *int32, out *int8)
// As hiddenNEON: the 16 hidden units, each clamp((Σ w·in + b + 16) >> 5,
// 0, 127), the products summed in pairs (PMADDWD).
TEXT ·hiddenSSE(SB), NOSPLIT, $0-32
	MOVQ	input+0(FP), SI
	MOVQ	weights+8(FP), BX
	MOVQ	bias+16(FP), R8
	MOVQ	out+24(FP), DI
	MOVOU	(SI), X0
	MOVOU	16(SI), X1
	SEXTLO(X0, X2)
	SEXTHI(X0, X3)
	SEXTLO(X1, X4)
	SEXTHI(X1, X5)
	MOVQ	$16, CX
textneuron:
	MOVOU	(BX), X6
	MOVOU	16(BX), X7
	ADDQ	$32, BX
	SEXTLO(X6, X8)
	SEXTHI(X6, X9)
	SEXTLO(X7, X10)
	SEXTHI(X7, X11)
	PMADDWL	X2, X8
	PMADDWL	X3, X9
	PMADDWL	X4, X10
	PMADDWL	X5, X11
	PADDL	X9, X8
	PADDL	X11, X10
	PADDL	X10, X8
	PSHUFL	$0x4E, X8, X9
	PADDL	X9, X8
	PSHUFL	$0xB1, X8, X9
	PADDL	X9, X8
	MOVL	X8, AX
	ADDL	(R8), AX
	ADDQ	$4, R8
	ADDL	$16, AX
	SARL	$5, AX
	XORL	DX, DX
	CMPL	AX, $0
	CMOVLLT	DX, AX
	MOVL	$127, DX
	CMPL	AX, DX
	CMOVLGT	DX, AX
	MOVB	AX, (DI)
	ADDQ	$1, DI
	DECQ	CX
	JNZ	textneuron
	RET

// func cellStatsSSE(p *byte) (lo, hi, sum uint64)
// The least, greatest and sum of 64 bytes.
TEXT ·cellStatsSSE(SB), NOSPLIT, $0-32
	MOVQ	p+0(FP), SI
	MOVOU	(SI), X0
	MOVOU	16(SI), X1
	MOVOU	32(SI), X2
	MOVOU	48(SI), X3
	// the sum
	PXOR	X15, X15
	MOVOA	X0, X4
	PSADBW	X15, X4
	MOVOA	X1, X5
	PSADBW	X15, X5
	PADDQ	X5, X4
	MOVOA	X2, X5
	PSADBW	X15, X5
	PADDQ	X5, X4
	MOVOA	X3, X5
	PSADBW	X15, X5
	PADDQ	X5, X4
	MOVOA	X4, X5
	PSRLO	$8, X5
	PADDQ	X5, X4
	MOVQ	X4, R10
	// the least
	MOVOA	X0, X4
	PMINUB	X1, X4
	PMINUB	X2, X4
	PMINUB	X3, X4
	MOVOA	X4, X5
	PSRLO	$8, X5
	PMINUB	X5, X4
	MOVOA	X4, X5
	PSRLO	$4, X5
	PMINUB	X5, X4
	MOVOA	X4, X5
	PSRLO	$2, X5
	PMINUB	X5, X4
	MOVOA	X4, X5
	PSRLO	$1, X5
	PMINUB	X5, X4
	MOVQ	X4, R8
	ANDQ	$0xff, R8
	// the greatest
	MOVOA	X0, X4
	PMAXUB	X1, X4
	PMAXUB	X2, X4
	PMAXUB	X3, X4
	MOVOA	X4, X5
	PSRLO	$8, X5
	PMAXUB	X5, X4
	MOVOA	X4, X5
	PSRLO	$4, X5
	PMAXUB	X5, X4
	MOVOA	X4, X5
	PSRLO	$2, X5
	PMAXUB	X5, X4
	MOVOA	X4, X5
	PSRLO	$1, X5
	PMAXUB	X5, X4
	MOVQ	X4, R9
	ANDQ	$0xff, R9
	MOVQ	R8, lo+8(FP)
	MOVQ	R9, hi+16(FP)
	MOVQ	R10, sum+24(FP)
	RET
