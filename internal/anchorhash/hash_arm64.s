//go:build arm64 && !purego

#include "textflag.h"

TEXT ·project16(SB), NOSPLIT, $0-40
	MOVD input+0(FP), R0
	MOVD weights+8(FP), R1
	MOVD bias+16(FP), R2
	MOVD out+24(FP), R3
	MOVD count+32(FP), R4
	VLD1 (R2), [V0.S4, V1.S4, V2.S4, V3.S4]
project:
	VLD1R (R0), [V4.S4]
	ADD $4, R0
	VLD1.P 64(R1), [V16.S4, V17.S4, V18.S4, V19.S4]
	VFMLA V16.S4, V4.S4, V0.S4
	VFMLA V17.S4, V4.S4, V1.S4
	VFMLA V18.S4, V4.S4, V2.S4
	VFMLA V19.S4, V4.S4, V3.S4
	SUBS $1, R4
	BNE project
	VST1 [V0.S4, V1.S4, V2.S4, V3.S4], (R3)
	RET
