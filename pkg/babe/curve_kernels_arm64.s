//go:build arm64 && !purego

#include "textflag.h"

// Interior correction sums lie in [-4*255*256, 4*255*256].
// SQRDMULH(s, factor<<15) = (s*factor + 32768)>>16 exactly,
// including negative ties. Every pixel has a zero fourth lane.
TEXT ·crvDiffuseNEON(SB), NOSPLIT, $0-36
	MOVD c+0(FP), R0
	MOVD runs+8(FP), R1
	MOVD n+16(FP), R2
	MOVD w+24(FP), R3
	MOVW factor+32(FP), R4
	VDUP R4, V4.S4
	MOVD $16, R5
	MUL R5, R3, R6 // row stride in bytes
	CBZ R2, crvdone
crvrun:
	MOVWU 0(R1), R7 // y
	MOVWU 4(R1), R8 // x
	MOVWU 8(R1), R9 // number of cells, spaced two pixels apart
	MADD R3, R8, R7, R7
	MADD R5, R0, R7, R7 // centre
	SUB $16, R7, R10
	ADD $16, R7, R11
	SUB R6, R7, R12
	ADD R6, R7, R13
	CBZ R9, crvnext
crvcell:
	VLD1 (R10), [V0.S4]
	ADD $32, R10
	VLD1 (R11), [V1.S4]
	ADD $32, R11
	VLD1 (R12), [V2.S4]
	ADD $32, R12
	VLD1 (R13), [V3.S4]
	ADD $32, R13

	VADD V1.S4, V0.S4, V0.S4
	VADD V2.S4, V0.S4, V0.S4
	VADD V3.S4, V0.S4, V0.S4
	WORD $0x6ea4b400 // SQRDMULH V0.4S, V0.4S, V4.4S
	VST1 [V0.S4], (R7)
	ADD $32, R7
	SUBS $1, R9
	BNE crvcell
crvnext:
	ADD $12, R1
	SUBS $1, R2
	BNE crvrun
crvdone:
	RET
