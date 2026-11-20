//go:build amd64 && !purego

#include "textflag.h"

// func pyr2SSE(r0, r1 *byte, sum *uint16, lo, hi *byte, n int):
// for each 2x2 block of rows r0 and r1 (n blocks, a multiple of 16): its
// sum, least and greatest value (as pyr2NEON).
TEXT ·pyr2SSE(SB), NOSPLIT, $0-48
	MOVQ	r0+0(FP), SI
	MOVQ	r1+8(FP), BX
	MOVQ	sum+16(FP), DI
	MOVQ	lo+24(FP), R8
	MOVQ	hi+32(FP), R9
	MOVQ	n+40(FP), CX
	TESTQ	CX, CX
	JZ	pyrdone
	PXOR	X15, X15
	PCMPEQW	X14, X14
	PSRLW	$15, X14 // words of 1
	PCMPEQW	X13, X13
	PSRLW	$8, X13 // words of 0x00ff
pyrloop:
	MOVOU	(SI), X0
	MOVOU	16(SI), X1
	MOVOU	(BX), X2
	MOVOU	16(BX), X3
	// sums: the rows widened and added, neighbours paired, packed
	MOVOA	X0, X4
	PUNPCKLBW	X15, X4
	MOVOA	X2, X5
	PUNPCKLBW	X15, X5
	PADDW	X5, X4
	PMADDWL	X14, X4
	MOVOA	X0, X5
	PUNPCKHBW	X15, X5
	MOVOA	X2, X6
	PUNPCKHBW	X15, X6
	PADDW	X6, X5
	PMADDWL	X14, X5
	PACKSSLW	X5, X4
	MOVOU	X4, (DI)
	MOVOA	X1, X4
	PUNPCKLBW	X15, X4
	MOVOA	X3, X5
	PUNPCKLBW	X15, X5
	PADDW	X5, X4
	PMADDWL	X14, X4
	MOVOA	X1, X5
	PUNPCKHBW	X15, X5
	MOVOA	X3, X6
	PUNPCKHBW	X15, X6
	PADDW	X6, X5
	PMADDWL	X14, X5
	PACKSSLW	X5, X4
	MOVOU	X4, 16(DI)
	// least: the rows' first, then neighbours paired
	MOVOA	X0, X4
	PMINUB	X2, X4
	MOVOA	X1, X5
	PMINUB	X3, X5
	MOVOA	X4, X6
	PSRLW	$8, X6
	PAND	X13, X4
	PMINUB	X6, X4
	MOVOA	X5, X7
	PSRLW	$8, X7
	PAND	X13, X5
	PMINUB	X7, X5
	PACKUSWB	X5, X4
	MOVOU	X4, (R8)
	// greatest
	MOVOA	X0, X4
	PMAXUB	X2, X4
	MOVOA	X1, X5
	PMAXUB	X3, X5
	MOVOA	X4, X6
	PSRLW	$8, X6
	PAND	X13, X4
	PMAXUB	X6, X4
	MOVOA	X5, X7
	PSRLW	$8, X7
	PAND	X13, X5
	PMAXUB	X7, X5
	PACKUSWB	X5, X4
	MOVOU	X4, (R9)
	ADDQ	$32, SI
	ADDQ	$32, BX
	ADDQ	$32, DI
	ADDQ	$16, R8
	ADDQ	$16, R9
	SUBQ	$16, CX
	JNZ	pyrloop
pyrdone:
	RET
