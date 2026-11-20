//go:build amd64 && !purego

#include "textflag.h"

// ADD3 adds the 16 bytes at R, R+1, R+2 to the words X0 (low) and X1 (high)
// (X15 is zero).
#define ADD3(R) \
	MOVOU	(R), X2; MOVOA X2, X3; PUNPCKLBW X15, X2; PUNPCKHBW X15, X3; PADDW X2, X0; PADDW X3, X1; \
	MOVOU	1(R), X2; MOVOA X2, X3; PUNPCKLBW X15, X2; PUNPCKHBW X15, X3; PADDW X2, X0; PADDW X3, X1; \
	MOVOU	2(R), X2; MOVOA X2, X3; PUNPCKLBW X15, X2; PUNPCKHBW X15, X3; PADDW X2, X0; PADDW X3, X1

// func box3RowSSE(p, c, n, o *byte, cnt int): o[i] = (the 3x3 sum around
// x = i+1 + 4) / 9 for i < cnt (a multiple of 16), as (s+4)·7282 >> 16.
TEXT ·box3RowSSE(SB), NOSPLIT, $0-40
	MOVQ	p+0(FP), SI
	MOVQ	c+8(FP), BX
	MOVQ	n+16(FP), CX
	MOVQ	o+24(FP), DI
	MOVQ	cnt+32(FP), DX
	TESTQ	DX, DX
	JZ	b3done
	PXOR	X15, X15
	MOVL	$0x00040004, AX
	MOVQ	AX, X14
	PSHUFL	$0, X14, X14
	MOVL	$0x1c721c72, AX // 7282 twice
	MOVQ	AX, X13
	PSHUFL	$0, X13, X13
b3loop:
	MOVOA	X14, X0
	MOVOA	X14, X1
	ADD3(SI)
	ADD3(BX)
	ADD3(CX)
	PMULHUW	X13, X0
	PMULHUW	X13, X1
	PACKUSWB	X1, X0
	MOVOU	X0, (DI)
	ADDQ	$16, SI
	ADDQ	$16, BX
	ADDQ	$16, CX
	ADDQ	$16, DI
	SUBQ	$16, DX
	JNZ	b3loop
b3done:
	RET

// PFXW and PFXD turn the uint16 / uint32 lanes of X into prefix sums.
#define PFXW(X) \
	MOVOA	X, X11; PSLLO $2, X11; PADDW X11, X; \
	MOVOA	X, X11; PSLLO $4, X11; PADDW X11, X; \
	MOVOA	X, X11; PSLLO $8, X11; PADDW X11, X

#define PFXD(X) \
	MOVOA	X, X11; PSLLO $4, X11; PADDL X11, X; \
	MOVOA	X, X11; PSLLO $8, X11; PADDL X11, X

// SATGRP adds four entries {Σv | Σsm<<32, Σv²} (as uint32 lanes vp, smp,
// sqp, 0) to the row above (DI) and stores them (R8). VP is clobbered.
#define SATGRP(VP, SMP, SQ) \
	MOVOA	VP, X6; PUNPCKLLQ SMP, X6; MOVOA SQ, X7; PUNPCKLLQ X15, X7; \
	MOVOA	X6, X8; PUNPCKLQDQ X7, X8; PUNPCKHQDQ X7, X6; \
	MOVOU	(DI), X9; PADDL X9, X8; MOVOU X8, (R8); \
	MOVOU	16(DI), X9; PADDL X9, X6; MOVOU X6, 16(R8); \
	PUNPCKHLQ	SMP, VP; MOVOA SQ, X7; PUNPCKHLQ X15, X7; \
	MOVOA	VP, X8; PUNPCKLQDQ X7, X8; PUNPCKHQDQ X7, VP; \
	MOVOU	32(DI), X9; PADDL X9, X8; MOVOU X8, 32(R8); \
	MOVOU	48(DI), X9; PADDL X9, VP; MOVOU VP, 48(R8); \
	ADDQ	$64, DI; ADDQ $64, R8

// func satRowsSSE(src, sm *byte, W int, sat *[2]uint64, rows int)
// As satRowsNEON, eight pixels a step.
TEXT ·satRowsSSE(SB), NOSPLIT, $0-40
	MOVQ	src+0(FP), R11
	MOVQ	sm+8(FP), R12
	MOVQ	W+16(FP), R10
	MOVQ	sat+24(FP), R13
	MOVQ	rows+32(FP), CX
	TESTQ	CX, CX
	JZ	satdone
	PXOR	X15, X15
satrow:
	MOVQ	R11, SI
	MOVQ	R12, BX
	MOVQ	R13, DI
	LEAQ	1040(R13), R8
	PXOR	X14, X14
	PXOR	X13, X13
	PXOR	X12, X12
	MOVQ	$8, R9
satchunk:
	MOVQ	(SI), X0
	MOVQ	(BX), X1
	PUNPCKLBW	X15, X0
	PUNPCKLBW	X15, X1
	MOVOA	X0, X2
	PMULLW	X0, X2
	PFXW(X0)
	PFXW(X1)
	PADDW	X14, X0
	PSHUFHW	$0xFF, X0, X14
	PUNPCKHQDQ	X14, X14
	PADDW	X13, X1
	PSHUFHW	$0xFF, X1, X13
	PUNPCKHQDQ	X13, X13
	MOVOA	X2, X3
	PUNPCKLWL	X15, X2
	PUNPCKHWL	X15, X3
	PFXD(X2)
	PFXD(X3)
	PADDL	X12, X2
	PSHUFD	$0xFF, X2, X12
	PADDL	X12, X3
	PSHUFD	$0xFF, X3, X12
	MOVOA	X0, X4
	PUNPCKLWL	X15, X4
	MOVOA	X1, X5
	PUNPCKLWL	X15, X5
	SATGRP(X4, X5, X2)
	MOVOA	X0, X4
	PUNPCKHWL	X15, X4
	MOVOA	X1, X5
	PUNPCKHWL	X15, X5
	SATGRP(X4, X5, X3)
	ADDQ	$8, SI
	ADDQ	$8, BX
	DECQ	R9
	JNZ	satchunk
	ADDQ	R10, R11
	ADDQ	R10, R12
	ADDQ	$1040, R13
	DECQ	CX
	JNZ	satrow
satdone:
	RET

// C2SUM sums the 2x2 cells of sixteen columns at off of rows SI and BX into
// eight words stored at off(DI). X14 holds word ones, X15 zero.
#define C2SUM(off) \
	MOVOU	off(SI), X0; MOVOU off(BX), X2; \
	MOVOA	X0, X1; PUNPCKLBW X15, X0; PUNPCKHBW X15, X1; \
	MOVOA	X2, X3; PUNPCKLBW X15, X2; PUNPCKHBW X15, X3; \
	PADDW	X2, X0; PADDW X3, X1; \
	PMADDWL	X14, X0; PMADDWL X14, X1; PACKSSLW X1, X0; \
	MOVOU	X0, off(DI)

// func cell2SumsSSE(src *byte, W int, dst *uint16)
TEXT ·cell2SumsSSE(SB), NOSPLIT, $0-24
	MOVQ	src+0(FP), SI
	MOVQ	W+8(FP), DX
	MOVQ	dst+16(FP), DI
	PXOR	X15, X15
	MOVQ	$0x0001000100010001, AX
	MOVQ	AX, X14
	PUNPCKLQDQ	X14, X14
	MOVQ	$32, CX
c2loop:
	LEAQ	(SI)(DX*1), BX
	C2SUM(0)
	C2SUM(16)
	C2SUM(32)
	C2SUM(48)
	LEAQ	(SI)(DX*2), SI
	ADDQ	$64, DI
	DECQ	CX
	JNZ	c2loop
	RET

// BLUROUT writes (the uint16 sums X0, X1) · inv (X13) + 2^15 >> 16 as 16
// bytes to (R): the product's high word plus the low word's top bit.
#define BLUROUT(R) \
	MOVOA	X0, X2; PMULHUW X13, X2; MOVOA X0, X3; PMULLW X13, X3; PSRLW $15, X3; PADDW X3, X2; \
	MOVOA	X1, X4; PMULHUW X13, X4; MOVOA X1, X5; PMULLW X13, X5; PSRLW $15, X5; PADDW X5, X4; \
	PACKUSWB	X4, X2; MOVOU X2, (R)

// func hBlurSSE(row, out *byte, taps, inv, cnt int): as hBlurNEON.
TEXT ·hBlurSSE(SB), NOSPLIT, $0-40
	MOVQ	row+0(FP), SI
	MOVQ	out+8(FP), DI
	MOVQ	taps+16(FP), BX
	MOVQ	inv+24(FP), AX
	MOVQ	cnt+32(FP), DX
	TESTQ	DX, DX
	JZ	hbdone
	PXOR	X15, X15
	MOVQ	AX, X13
	PSHUFLW	$0, X13, X13
	PSHUFL	$0, X13, X13
hbloop:
	PXOR	X0, X0
	PXOR	X1, X1
	MOVQ	SI, R8
	MOVQ	BX, CX
hbtap:
	MOVOU	(R8), X2
	MOVOA	X2, X3
	PUNPCKLBW	X15, X2
	PUNPCKHBW	X15, X3
	PADDW	X2, X0
	PADDW	X3, X1
	INCQ	R8
	DECQ	CX
	JNZ	hbtap
	BLUROUT(DI)
	ADDQ	$16, SI
	ADDQ	$16, DI
	SUBQ	$16, DX
	JNZ	hbloop
hbdone:
	RET

// func vBlurSSE(col *uint16, add, sub, out *byte, inv, cnt int): as
// vBlurNEON.
TEXT ·vBlurSSE(SB), NOSPLIT, $0-48
	MOVQ	col+0(FP), SI
	MOVQ	add+8(FP), BX
	MOVQ	sub+16(FP), CX
	MOVQ	out+24(FP), DI
	MOVQ	inv+32(FP), AX
	MOVQ	cnt+40(FP), DX
	TESTQ	DX, DX
	JZ	vbdone
	PXOR	X15, X15
	MOVQ	AX, X13
	PSHUFLW	$0, X13, X13
	PSHUFL	$0, X13, X13
vbloop:
	MOVOU	(SI), X0
	MOVOU	16(SI), X1
	BLUROUT(DI)
	MOVOU	(BX), X2
	MOVOA	X2, X3
	PUNPCKLBW	X15, X2
	PUNPCKHBW	X15, X3
	PADDW	X2, X0
	PADDW	X3, X1
	MOVOU	(CX), X2
	MOVOA	X2, X3
	PUNPCKLBW	X15, X2
	PUNPCKHBW	X15, X3
	PSUBW	X2, X0
	PSUBW	X3, X1
	MOVOU	X0, (SI)
	MOVOU	X1, 16(SI)
	ADDQ	$32, SI
	ADDQ	$16, BX
	ADDQ	$16, CX
	ADDQ	$16, DI
	SUBQ	$16, DX
	JNZ	vbloop
vbdone:
	RET
