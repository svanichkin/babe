//go:build amd64 && !purego

#include "textflag.h"

// func upRowSSE(dst, near, far *byte, n8 int)
// As upRowNEON: the outputs 2i and 2i+1 of the source pixels i = 1 to
// 8·n8 (dst at output 2; near and far at source pixel 0).
TEXT ·upRowSSE(SB), NOSPLIT, $0-32
	MOVQ	dst+0(FP), DI
	MOVQ	near+8(FP), SI
	MOVQ	far+16(FP), DX
	MOVQ	n8+24(FP), CX
	PXOR	X7, X7
	MOVQ	$0x0008000800080008, AX
	MOVQ	AX, X6
	PUNPCKLQDQ	X6, X6
uploop:
	MOVQ	(SI), X0
	MOVQ	1(SI), X1
	MOVQ	2(SI), X2
	MOVQ	(DX), X3
	MOVQ	1(DX), X4
	MOVQ	2(DX), X5
	PUNPCKLBW	X7, X0
	PUNPCKLBW	X7, X1
	PUNPCKLBW	X7, X2
	PUNPCKLBW	X7, X3
	PUNPCKLBW	X7, X4
	PUNPCKLBW	X7, X5
	MOVO	X0, X8
	PADDW	X0, X0
	PADDW	X8, X0
	PADDW	X3, X0 // v[i-1]
	MOVO	X1, X8
	PADDW	X1, X1
	PADDW	X8, X1
	PADDW	X4, X1 // v[i]
	MOVO	X2, X8
	PADDW	X2, X2
	PADDW	X8, X2
	PADDW	X5, X2 // v[i+1]
	MOVO	X1, X8
	PADDW	X1, X1
	PADDW	X8, X1 // 3v[i]
	PADDW	X6, X1 // + 8
	PADDW	X1, X0
	PADDW	X1, X2
	PSRLW	$4, X0 // even
	PSRLW	$4, X2 // odd
	PACKUSWB	X0, X0
	PACKUSWB	X2, X2
	PUNPCKLBW	X2, X0
	MOVOU	X0, (DI)
	ADDQ	$8, SI
	ADDQ	$8, DX
	ADDQ	$16, DI
	DECQ	CX
	JNZ	uploop
	RET
