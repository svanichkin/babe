//go:build arm64 && !purego

#include "textflag.h"

// Recenter uint8 vectors and reduce the two eight-lane products in int32.
TEXT ·inferRegionHash(SB), NOSPLIT, $0-18
	MOVD input+0(FP), R0
	MOVD weights+8(FP), R1
	VLD1 (R0), [V0.B16]
	VMOVI $128, V15.B16
	VEOR V15.B16, V0.B16, V0.B16
	VSXTL V0.B8, V2.H8
	VSXTL2 V0.B16, V3.H8
	MOVD $4096, R4
	MOVD $1, R5
	MOVD ZR, R6
neuron:
	VLD1.P 16(R1), [V0.B16]
	VEOR V15.B16, V0.B16, V0.B16
	VSXTL V0.B8, V4.H8
	VSXTL2 V0.B16, V5.H8
	VMUL V2.H8, V4.H8, V4.H8
	VMUL V3.H8, V5.H8, V5.H8
	VSXTL V4.H4, V6.S4
	VSXTL2 V4.H8, V7.S4
	VSXTL V5.H4, V8.S4
	VSXTL2 V5.H8, V9.S4
	VADD V7.S4, V6.S4, V6.S4
	VADD V8.S4, V6.S4, V6.S4
	VADD V9.S4, V6.S4, V6.S4
	VADDV V6.S4, V6
	VMOV V6.S[0], R7
	CMPW $0, R7
	CSELW GE, R5, ZR, R7
	ORRW R7, R6, R6
	LSLW $1, R5, R5
	CMPW R4, R5
	BNE neuron
	MOVH R6, ret+16(FP)
	RET
