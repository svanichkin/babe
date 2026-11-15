//go:build amd64 && !purego

#include "textflag.h"

// Pair minima of bytes: V's words become min(b[2i], b[2i+1]) (zero high
// bytes); maxima need the mask X14 (0x00FF words). Quad: then of word pairs
// into dwords (X15: 0x000000FF dwords).
#define MIN2(V, T) MOVOA V, T; PSRLW $8, T; PMINUB T, V
#define MAX2(V, T) MOVOA V, T; PSRLW $8, T; PMAXUB T, V; PAND X14, V
#define MIN4(V, T) MIN2(V, T); MOVOA V, T; PSRLL $16, T; PMINUB T, V
#define MAX4(V, T) MAX2(V, T); MOVOA V, T; PSRLL $16, T; PMAXUB T, V; PAND X15, V

#define MASKS MOVL $0x00ff00ff, AX; MOVQ AX, X14; PSHUFL $0, X14, X14; MOVL $0xff, AX; MOVQ AX, X15; PSHUFL $0, X15, X15

// ROW41 stores the 4x1 minima and maxima of the row at R (64 bytes).
#define ROW41(R) \
	MOVOU	(R), X0; MOVOU 16(R), X1; MOVOU 32(R), X2; MOVOU 48(R), X3; \
	MOVOA	X0, X4; MOVOA X1, X5; MOVOA X2, X6; MOVOA X3, X7; \
	MIN4(X4, X8); MIN4(X5, X8); MIN4(X6, X8); MIN4(X7, X8); \
	PACKSSLW X5, X4; PACKSSLW X7, X6; PACKUSWB X6, X4; MOVOU X4, (R10); ADDQ $16, R10; \
	MAX4(X0, X8); MAX4(X1, X8); MAX4(X2, X8); MAX4(X3, X8); \
	PACKSSLW X1, X0; PACKSSLW X3, X2; PACKUSWB X2, X0; MOVOU X0, (R11); ADDQ $16, R11

// ROW22 stores the 2x2 minima and maxima of the rows at A and B.
#define ROW22(A, B) \
	MOVOU	(A), X0; MOVOU 16(A), X1; MOVOU 32(A), X2; MOVOU 48(A), X3; \
	MOVOU	(B), X4; MOVOU 16(B), X5; MOVOU 32(B), X6; MOVOU 48(B), X7; \
	MOVOA	X0, X8; MOVOA X1, X9; MOVOA X2, X10; MOVOA X3, X11; \
	PMINUB	X4, X8; PMINUB X5, X9; PMINUB X6, X10; PMINUB X7, X11; \
	PMAXUB	X4, X0; PMAXUB X5, X1; PMAXUB X6, X2; PMAXUB X7, X3; \
	MIN2(X8, X12); MIN2(X9, X12); MIN2(X10, X12); MIN2(X11, X12); \
	PACKUSWB X9, X8; PACKUSWB X11, X10; MOVOU X8, (R12); MOVOU X10, 16(R12); ADDQ $32, R12; \
	MAX2(X0, X12); MAX2(X1, X12); MAX2(X2, X12); MAX2(X3, X12); \
	PACKUSWB X1, X0; PACKUSWB X3, X2; MOVOU X0, (R13); MOVOU X2, 16(R13); ADDQ $32, R13

// COL14 stores the 1x4 minima and maxima of 16 columns at offset O.
#define COL14(O) \
	MOVOU	O(SI), X0; MOVOU O(BX), X1; MOVOU O(CX), X2; MOVOU O(DX), X3; \
	MOVOA	X0, X4; PMINUB X1, X4; PMINUB X2, X4; PMINUB X3, X4; MOVOU X4, O(R14); \
	PMAXUB	X1, X0; PMAXUB X2, X0; PMAXUB X3, X0; MOVOU X0, O(R15)

// func boundsBase64SSE(sm *byte, W int, l41, h41, l14, h14, l22, h22 *byte)
TEXT ·boundsBase64SSE(SB), NOSPLIT, $0-64
	MOVQ	sm+0(FP), SI
	MOVQ	W+8(FP), R8
	MOVQ	l41+16(FP), R10
	MOVQ	h41+24(FP), R11
	MOVQ	l14+32(FP), R14
	MOVQ	h14+40(FP), R15
	MOVQ	l22+48(FP), R12
	MOVQ	h22+56(FP), R13
	MASKS
	MOVQ	$16, DI
bbloop:
	LEAQ	(SI)(R8*1), BX // row 1
	LEAQ	(BX)(R8*1), CX // row 2
	LEAQ	(CX)(R8*1), DX // row 3
	ROW41(SI)
	ROW41(BX)
	ROW41(CX)
	ROW41(DX)
	ROW22(SI, BX)
	ROW22(CX, DX)
	COL14(0)
	COL14(16)
	COL14(32)
	COL14(48)
	ADDQ	$64, R14
	ADDQ	$64, R15
	LEAQ	(DX)(R8*1), SI // the next four rows
	SUBQ	$1, DI
	JNZ	bbloop
	RET

// func boundsPairsSSE(lo, hi, sl, sh *byte, n int)
TEXT ·boundsPairsSSE(SB), NOSPLIT, $0-40
	MOVQ	lo+0(FP), DI
	MOVQ	hi+8(FP), R9
	MOVQ	sl+16(FP), SI
	MOVQ	sh+24(FP), BX
	MOVQ	n+32(FP), CX
	TESTQ	CX, CX
	JZ	bpdone
	MASKS
bploop:
	MOVOU	(SI), X0
	MOVOU	16(SI), X1
	MIN2(X0, X8)
	MIN2(X1, X8)
	PACKUSWB	X1, X0
	MOVOU	X0, (DI)
	MOVOU	(BX), X2
	MOVOU	16(BX), X3
	MAX2(X2, X8)
	MAX2(X3, X8)
	PACKUSWB	X3, X2
	MOVOU	X2, (R9)
	ADDQ	$32, SI
	ADDQ	$32, BX
	ADDQ	$16, DI
	ADDQ	$16, R9
	SUBQ	$16, CX
	JNZ	bploop
bpdone:
	RET

// func boundsRowsSSE(lo, hi, al, ah, bl, bh *byte, n int)
TEXT ·boundsRowsSSE(SB), NOSPLIT, $0-56
	MOVQ	lo+0(FP), DI
	MOVQ	hi+8(FP), R9
	MOVQ	al+16(FP), SI
	MOVQ	ah+24(FP), BX
	MOVQ	bl+32(FP), CX
	MOVQ	bh+40(FP), DX
	MOVQ	n+48(FP), R8
	TESTQ	R8, R8
	JZ	brdone
brloop:
	MOVOU	(SI), X0
	MOVOU	(CX), X1
	PMINUB	X1, X0
	MOVOU	X0, (DI)
	MOVOU	(BX), X2
	MOVOU	(DX), X3
	PMAXUB	X3, X2
	MOVOU	X2, (R9)
	ADDQ	$16, SI
	ADDQ	$16, BX
	ADDQ	$16, CX
	ADDQ	$16, DX
	ADDQ	$16, DI
	ADDQ	$16, R9
	SUBQ	$16, R8
	JNZ	brloop
brdone:
	RET
