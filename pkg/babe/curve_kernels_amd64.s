//go:build amd64 && !purego

#include "textflag.h"

// func crvDiffuseSSE(c *int32, runs *crvRun, n, w int, factor int32)
// As crvDiffuseNEON: each cell (four int32 lanes, the fourth zero) the sum
// of its four neighbours s, (s*factor + 32768) >> 16 (arithmetic). SSE2
// multiplies unsigned only (PMULUDQ): a negative s as unsigned gives
// s*factor + factor<<32, taken back off.
TEXT ·crvDiffuseSSE(SB), NOSPLIT, $0-36
	MOVQ	c+0(FP), DI
	MOVQ	runs+8(FP), SI
	MOVQ	n+16(FP), CX
	MOVQ	w+24(FP), R13
	MOVL	factor+32(FP), AX
	MOVQ	AX, X8
	PSHUFL	$0, X8, X8 // the factor in every lane
	SHLQ	$32, AX
	MOVQ	AX, X9
	PUNPCKLQDQ	X9, X9 // factor<<32 in each qword
	MOVQ	$32768, AX
	MOVQ	AX, X10
	PUNPCKLQDQ	X10, X10 // the rounding in each qword
	PCMPEQL	X11, X11
	PSRLQ	$32, X11 // the low dword of each qword
	MOVQ	R13, R8
	SHLQ	$4, R8 // a row in bytes
	MOVQ	R8, DX
	NEGQ	DX
	TESTQ	CX, CX
	JZ	crvdone
crvrun:
	MOVLQZX	0(SI), R9 // y
	MOVLQZX	4(SI), R10 // x
	MOVLQZX	8(SI), R11 // cells, two pixels apart
	IMULQ	R13, R9
	ADDQ	R10, R9
	SHLQ	$4, R9
	LEAQ	(DI)(R9*1), R12 // the centre
	TESTQ	R11, R11
	JZ	crvnext
crvcell:
	MOVOU	-16(R12), X0
	MOVOU	16(R12), X1
	PADDL	X1, X0
	MOVOU	(R12)(DX*1), X1
	PADDL	X1, X0
	MOVOU	(R12)(R8*1), X1
	PADDL	X1, X0
	MOVOA	X0, X1
	PSRAL	$31, X1 // the negative lanes
	// lanes 0 and 2
	MOVOA	X0, X2
	PMULULQ	X8, X2
	PADDQ	X10, X2
	PSHUFL	$0xA0, X1, X3
	PAND	X9, X3
	PSUBQ	X3, X2
	PSRLQ	$16, X2
	PAND	X11, X2
	// lanes 1 and 3
	MOVOA	X0, X4
	PSRLQ	$32, X4
	PMULULQ	X8, X4
	PADDQ	X10, X4
	PSHUFL	$0xF5, X1, X5
	PAND	X9, X5
	PSUBQ	X5, X4
	PSRLQ	$16, X4
	PSLLQ	$32, X4
	POR	X4, X2
	MOVOU	X2, (R12)
	ADDQ	$32, R12
	DECQ	R11
	JNZ	crvcell
crvnext:
	ADDQ	$12, SI
	DECQ	CX
	JNZ	crvrun
crvdone:
	RET
