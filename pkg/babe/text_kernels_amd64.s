//go:build amd64 && !purego

#include "textflag.h"

// func vsumSSE(rows **byte, wts *uint16, k int, dst *uint16, n int):
// dst[i] = Σ wts[j]·rows[j][i] (as vsumNEON).
TEXT ·vsumSSE(SB), NOSPLIT, $0-40
	MOVQ	rows+0(FP), R8
	MOVQ	wts+8(FP), R9
	MOVQ	k+16(FP), R10
	MOVQ	dst+24(FP), DI
	MOVQ	n+32(FP), CX
	TESTQ	CX, CX
	JZ	vdone
	PXOR	X15, X15
	XORQ	DX, DX // the offset into the rows
vchunk:
	PXOR	X4, X4
	PXOR	X5, X5
	MOVQ	R8, SI
	MOVQ	R9, BX
	MOVQ	R10, R11
vtap:
	MOVQ	(SI), AX
	ADDQ	$8, SI
	MOVWQZX	(BX), R12
	ADDQ	$2, BX
	MOVOU	(AX)(DX*1), X0
	MOVQ	R12, X6
	PSHUFLW	$0, X6, X6
	PSHUFL	$0, X6, X6
	MOVOA	X0, X1
	PUNPCKLBW	X15, X0
	PUNPCKHBW	X15, X1
	PMULLW	X6, X0
	PMULLW	X6, X1
	PADDW	X0, X4
	PADDW	X1, X5
	DECQ	R11
	JNZ	vtap
	MOVOU	X4, (DI)
	MOVOU	X5, 16(DI)
	ADDQ	$32, DI
	ADDQ	$16, DX
	CMPQ	DX, CX
	JLT	vchunk
vdone:
	RET

// func interleave3SSE(o, a, b, c *byte, n int): o[3i..3i+2] = a[i], b[i],
// c[i] for i < n (a multiple of 16). Each pixel is written as four bytes,
// the fourth overwritten by the next: o must hold a byte past 3n.
TEXT ·interleave3SSE(SB), NOSPLIT, $0-40
	MOVQ	o+0(FP), DI
	MOVQ	a+8(FP), R9
	MOVQ	b+16(FP), R10
	MOVQ	c+24(FP), R11
	MOVQ	n+32(FP), CX
	TESTQ	CX, CX
	JZ	idone
	PXOR	X15, X15
iloop:
	MOVOU	(R9), X0
	MOVOU	(R10), X1
	MOVOU	(R11), X2
	MOVOA	X0, X3
	PUNPCKLBW	X1, X3 // a b pairs, pixels 0-7
	MOVOA	X0, X4
	PUNPCKHBW	X1, X4 // pixels 8-15
	MOVOA	X2, X5
	PUNPCKLBW	X15, X5 // c 0, pixels 0-7
	MOVOA	X2, X6
	PUNPCKHBW	X15, X6 // pixels 8-15
	MOVOA	X3, X7
	PUNPCKLWL	X5, X7 // a b c 0, pixels 0-3
	PUNPCKHWL	X5, X3 // pixels 4-7
	MOVOA	X4, X8
	PUNPCKLWL	X6, X8 // pixels 8-11
	PUNPCKHWL	X6, X4 // pixels 12-15
	MOVQ	X7, AX
	MOVL	AX, 0(DI)
	SHRQ	$32, AX
	MOVL	AX, 3(DI)
	PSRLO	$8, X7
	MOVQ	X7, AX
	MOVL	AX, 6(DI)
	SHRQ	$32, AX
	MOVL	AX, 9(DI)
	MOVQ	X3, AX
	MOVL	AX, 12(DI)
	SHRQ	$32, AX
	MOVL	AX, 15(DI)
	PSRLO	$8, X3
	MOVQ	X3, AX
	MOVL	AX, 18(DI)
	SHRQ	$32, AX
	MOVL	AX, 21(DI)
	MOVQ	X8, AX
	MOVL	AX, 24(DI)
	SHRQ	$32, AX
	MOVL	AX, 27(DI)
	PSRLO	$8, X8
	MOVQ	X8, AX
	MOVL	AX, 30(DI)
	SHRQ	$32, AX
	MOVL	AX, 33(DI)
	MOVQ	X4, AX
	MOVL	AX, 36(DI)
	SHRQ	$32, AX
	MOVL	AX, 39(DI)
	PSRLO	$8, X4
	MOVQ	X4, AX
	MOVL	AX, 42(DI)
	SHRQ	$32, AX
	MOVL	AX, 45(DI)
	ADDQ	$16, R9
	ADDQ	$16, R10
	ADDQ	$16, R11
	ADDQ	$48, DI
	SUBQ	$16, CX
	JNZ	iloop
idone:
	RET
