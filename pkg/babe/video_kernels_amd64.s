//go:build amd64 && !purego

#include "textflag.h"

// Kernels of video's copies (video_kernels.go), SSE2: as the arm64 ones.

// VPFXD turns the four uint32 lanes of X into their inclusive prefix sums
// (X11 scratch).
#define VPFXD(X) \
	MOVOA	X, X11; PSLLO $4, X11; PADDL X11, X; \
	MOVOA	X, X11; PSLLO $8, X11; PADDL X11, X

// VROWADD turns the sixteen uint32 lanes X4-X7 (a row's values in order)
// into the row's running sums from X14 on (X14 then the last, in every
// lane), adds the row above (DI) and stores them (R8).
#define VROWADD \
	VPFXD(X4); VPFXD(X5); VPFXD(X6); VPFXD(X7); \
	PADDL	X14, X4; PSHUFL $0xFF, X4, X14; \
	PADDL	X14, X5; PSHUFL $0xFF, X5, X14; \
	PADDL	X14, X6; PSHUFL $0xFF, X6, X14; \
	PADDL	X14, X7; PSHUFL $0xFF, X7, X14; \
	MOVOU	0(DI), X8; PADDL X8, X4; MOVOU X4, 0(R8); \
	MOVOU	16(DI), X8; PADDL X8, X5; MOVOU X5, 16(R8); \
	MOVOU	32(DI), X8; PADDL X8, X6; MOVOU X6, 32(R8); \
	MOVOU	48(DI), X8; PADDL X8, X7; MOVOU X7, 48(R8); \
	ADDQ	$64, DI; ADDQ $64, R8

// WIDEN turns the eight uint16 lanes of X into uint32 lanes, the low four
// in A, the high four in B (X15 zero).
#define WIDEN(X, A, B) \
	MOVOA	X, A; PUNPCKLWL X15, A; \
	MOVOA	X, B; PUNPCKHWL X15, B

// func sadSSE(a, b *byte, stride, n16, rows int) uint32
TEXT ·sadSSE(SB), NOSPLIT, $0-44
	MOVQ	a+0(FP), SI
	MOVQ	b+8(FP), BX
	MOVQ	stride+16(FP), R10
	MOVQ	n16+24(FP), DX
	MOVQ	rows+32(FP), CX
	PXOR	X2, X2
	TESTQ	CX, CX
	JZ	saddone
	TESTQ	DX, DX
	JZ	saddone
sadrow:
	MOVQ	SI, R8
	MOVQ	BX, R9
	MOVQ	DX, R11
sadchunk:
	MOVOU	(R8), X0
	MOVOU	(R9), X1
	PSADBW	X1, X0
	PADDQ	X0, X2
	ADDQ	$16, R8
	ADDQ	$16, R9
	DECQ	R11
	JNZ	sadchunk
	ADDQ	R10, SI
	ADDQ	R10, BX
	DECQ	CX
	JNZ	sadrow
saddone:
	MOVOA	X2, X3
	PSRLO	$8, X3
	PADDQ	X3, X2
	MOVQ	X2, AX
	MOVL	AX, ret+40(FP)
	RET

// func satSqDiffSSE(src, ref *byte, W int, sat *uint32, rows int)
TEXT ·satSqDiffSSE(SB), NOSPLIT, $0-40
	MOVQ	src+0(FP), R11
	MOVQ	ref+8(FP), R12
	MOVQ	W+16(FP), R10
	MOVQ	sat+24(FP), R13
	MOVQ	rows+32(FP), CX
	TESTQ	CX, CX
	JZ	sqdone
	PXOR	X15, X15
sqrow:
	MOVQ	R11, SI
	MOVQ	R12, BX
	MOVQ	R13, DI
	LEAQ	260(R13), R8
	PXOR	X14, X14
	MOVQ	$4, R9
sqchunk:
	MOVOU	(SI), X0
	MOVOU	(BX), X1
	MOVOA	X0, X2
	PSUBUSB	X1, X2
	PSUBUSB	X0, X1
	POR	X2, X1
	MOVOA	X1, X2
	PUNPCKLBW	X15, X1
	PUNPCKHBW	X15, X2
	PMULLW	X1, X1
	PMULLW	X2, X2
	WIDEN(X1, X4, X5)
	WIDEN(X2, X6, X7)
	VROWADD
	ADDQ	$16, SI
	ADDQ	$16, BX
	DECQ	R9
	JNZ	sqchunk
	ADDQ	R10, R11
	ADDQ	R10, R12
	ADDQ	$260, R13
	DECQ	CX
	JNZ	sqrow
sqdone:
	RET

// func satSumSSE(src *byte, W int, sat *uint32, rows int)
TEXT ·satSumSSE(SB), NOSPLIT, $0-32
	MOVQ	src+0(FP), R11
	MOVQ	W+8(FP), R10
	MOVQ	sat+16(FP), R13
	MOVQ	rows+24(FP), CX
	TESTQ	CX, CX
	JZ	sumdone
	PXOR	X15, X15
sumrow:
	MOVQ	R11, SI
	MOVQ	R13, DI
	LEAQ	260(R13), R8
	PXOR	X14, X14
	MOVQ	$4, R9
sumchunk:
	MOVOU	(SI), X1
	MOVOA	X1, X2
	PUNPCKLBW	X15, X1
	PUNPCKHBW	X15, X2
	WIDEN(X1, X4, X5)
	WIDEN(X2, X6, X7)
	VROWADD
	ADDQ	$16, SI
	DECQ	R9
	JNZ	sumchunk
	ADDQ	R10, R11
	ADDQ	$260, R13
	DECQ	CX
	JNZ	sumrow
sumdone:
	RET

// func sadOffSSE(a, b *byte, stride, n16, rows, off int) uint32
// The sum of |a - (b + off)| (b + off clamped to 0-255) over rows rows of
// n16*16 bytes, stride apart: the clamped add as PADDUSB or PSUBUSB.
TEXT ·sadOffSSE(SB), NOSPLIT, $0-52
	MOVQ	a+0(FP), SI
	MOVQ	b+8(FP), BX
	MOVQ	stride+16(FP), R10
	MOVQ	n16+24(FP), DX
	MOVQ	rows+32(FP), CX
	MOVQ	off+40(FP), AX
	PXOR	X2, X2
	TESTQ	CX, CX
	JZ	sodone
	TESTQ	DX, DX
	JZ	sodone
	XORQ	R12, R12 // 0: add, 1: subtract
	TESTQ	AX, AX
	JNS	sopos
	NEGQ	AX
	MOVQ	$1, R12
sopos:
	MOVQ	AX, X5
	PUNPCKLBW	X5, X5 // the byte in every lane (SSE2)
	PSHUFLW	$0, X5, X5
	PSHUFL	$0, X5, X5
sorow:
	MOVQ	SI, R8
	MOVQ	BX, R9
	MOVQ	DX, R11
sochunk:
	MOVOU	(R8), X0
	MOVOU	(R9), X1
	TESTQ	R12, R12
	JNZ	sosub
	PADDUSB	X5, X1
	JMP	sosad
sosub:
	PSUBUSB	X5, X1
sosad:
	PSADBW	X1, X0
	PADDQ	X0, X2
	ADDQ	$16, R8
	ADDQ	$16, R9
	DECQ	R11
	JNZ	sochunk
	ADDQ	R10, SI
	ADDQ	R10, BX
	DECQ	CX
	JNZ	sorow
sodone:
	MOVOA	X2, X3
	PSRLO	$8, X3
	PADDQ	X3, X2
	MOVQ	X2, AX
	MOVL	AX, ret+48(FP)
	RET

// func sumSSE(a *byte, stride, n16, rows int) uint32
// The sum of the bytes of rows rows of n16*16 bytes, stride apart.
TEXT ·sumSSE(SB), NOSPLIT, $0-36
	MOVQ	a+0(FP), SI
	MOVQ	stride+8(FP), R10
	MOVQ	n16+16(FP), DX
	MOVQ	rows+24(FP), CX
	PXOR	X2, X2
	PXOR	X1, X1
	TESTQ	CX, CX
	JZ	sumdone
	TESTQ	DX, DX
	JZ	sumdone
sumrow:
	MOVQ	SI, R8
	MOVQ	DX, R11
sumchunk:
	MOVOU	(R8), X0
	PSADBW	X1, X0
	PADDQ	X0, X2
	ADDQ	$16, R8
	DECQ	R11
	JNZ	sumchunk
	ADDQ	R10, SI
	DECQ	CX
	JNZ	sumrow
sumdone:
	MOVOA	X2, X3
	PSRLO	$8, X3
	PADDQ	X3, X2
	MOVQ	X2, AX
	MOVL	AX, ret+32(FP)
	RET

// func tap6SSE(dst, a, b, c, d, e, f *byte, n16 int)
// 16 pixels a round: (a+f) + 5*(4*(c+d) - (b+e)), rounded by 32, clamped.
TEXT ·tap6SSE(SB), NOSPLIT, $0-64
	MOVQ	dst+0(FP), DI
	MOVQ	a+8(FP), AX
	MOVQ	b+16(FP), BX
	MOVQ	c+24(FP), CX
	MOVQ	d+32(FP), DX
	MOVQ	e+40(FP), SI
	MOVQ	f+48(FP), R8
	MOVQ	n16+56(FP), R9
	PXOR	X15, X15
	PCMPEQW	X14, X14
	PSRLW	$15, X14
	PSLLW	$4, X14 // 16
tap6loop:
	MOVOU	(AX), X0
	MOVOU	(R8), X1
	MOVOU	(BX), X2
	MOVOU	(SI), X3
	MOVOU	(CX), X4
	MOVOU	(DX), X5
	MOVO	X0, X6
	MOVO	X1, X7
	MOVO	X2, X8
	MOVO	X3, X9
	MOVO	X4, X10
	MOVO	X5, X11
	PUNPCKLBW	X15, X0
	PUNPCKLBW	X15, X1
	PUNPCKLBW	X15, X2
	PUNPCKLBW	X15, X3
	PUNPCKLBW	X15, X4
	PUNPCKLBW	X15, X5
	PUNPCKHBW	X15, X6
	PUNPCKHBW	X15, X7
	PUNPCKHBW	X15, X8
	PUNPCKHBW	X15, X9
	PUNPCKHBW	X15, X10
	PUNPCKHBW	X15, X11
	PADDW	X1, X0
	PADDW	X5, X4
	PSLLW	$2, X4
	PSUBW	X2, X4
	PSUBW	X3, X4
	MOVO	X4, X5
	PSLLW	$2, X5
	PADDW	X5, X4
	PADDW	X4, X0
	PADDW	X14, X0
	PSRAW	$5, X0
	PADDW	X7, X6
	PADDW	X11, X10
	PSLLW	$2, X10
	PSUBW	X8, X10
	PSUBW	X9, X10
	MOVO	X10, X11
	PSLLW	$2, X11
	PADDW	X11, X10
	PADDW	X10, X6
	PADDW	X14, X6
	PSRAW	$5, X6
	PACKUSWB	X6, X0
	MOVOU	X0, (DI)
	ADDQ	$16, AX
	ADDQ	$16, BX
	ADDQ	$16, CX
	ADDQ	$16, DX
	ADDQ	$16, SI
	ADDQ	$16, R8
	ADDQ	$16, DI
	DECQ	R9
	JNZ	tap6loop
	RET

// func avgSSE(dst, a, b *byte, n16 int)
TEXT ·avgSSE(SB), NOSPLIT, $0-32
	MOVQ	dst+0(FP), DI
	MOVQ	a+8(FP), SI
	MOVQ	b+16(FP), DX
	MOVQ	n16+24(FP), CX
avgloop:
	MOVOU	(SI), X0
	MOVOU	(DX), X1
	PAVGB	X1, X0
	MOVOU	X0, (DI)
	ADDQ	$16, SI
	ADDQ	$16, DX
	ADDQ	$16, DI
	DECQ	CX
	JNZ	avgloop
	RET

// func sad8SSE(a, b *byte, sa, sb, rows int) uint32
// The sum of |a - b| over rows rows of 8 bytes, a's rows sa apart, b's sb.
TEXT ·sad8SSE(SB), NOSPLIT, $0-44
	MOVQ	a+0(FP), SI
	MOVQ	b+8(FP), DI
	MOVQ	sa+16(FP), R8
	MOVQ	sb+24(FP), R9
	MOVQ	rows+32(FP), CX
	PXOR	X2, X2
	TESTQ	CX, CX
	JZ	sad8done
sad8row:
	MOVQ	(SI), X0
	MOVQ	(DI), X1
	PSADBW	X1, X0
	PADDQ	X0, X2
	ADDQ	R8, SI
	ADDQ	R9, DI
	DECQ	CX
	JNZ	sad8row
sad8done:
	MOVQ	X2, AX
	MOVL	AX, ret+40(FP)
	RET
