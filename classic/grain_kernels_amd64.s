//go:build amd64 && !purego

#include "textflag.h"

// func grainAddSSE(p *byte, s, t *int16, n int)
// As grainAddNEON: products as 32 bits from PMULLW and PMULHW, the sum
// saturated (equal after the clamp).
TEXT ·grainAddSSE(SB), NOSPLIT, $0-32
	MOVQ	p+0(FP), DI
	MOVQ	s+8(FP), SI
	MOVQ	t+16(FP), DX
	MOVQ	n+24(FP), CX
	TESTQ	CX, CX
	JZ	gadone
	PXOR	X15, X15
	MOVL	$8192, AX
	MOVD	AX, X14
	PSHUFD	$0, X14, X14
galoop:
	MOVQ	(DI), X0
	PUNPCKLBW	X15, X0
	MOVOU	(SI), X1
	MOVOU	(DX), X2
	MOVOA	X1, X3
	PMULLW	X2, X3
	MOVOA	X1, X4
	PMULHW	X2, X4
	MOVOA	X3, X5
	PUNPCKLWL	X4, X5
	PUNPCKHWL	X4, X3
	PADDL	X14, X5
	PADDL	X14, X3
	PSRAL	$14, X5
	PSRAL	$14, X3
	PACKSSLW	X3, X5
	PADDSW	X5, X0
	PACKUSWB	X0, X0
	MOVQ	X0, (DI)
	ADDQ	$8, DI
	ADDQ	$16, SI
	ADDQ	$16, DX
	SUBQ	$8, CX
	JNZ	galoop
gadone:
	RET
