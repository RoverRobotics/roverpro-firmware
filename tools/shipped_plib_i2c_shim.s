; Microchip legacy PIC24 peripheral library (plib) I2C functions, machine code only.
; Copyright Microchip Technology Inc. Microchip licence terms apply (see NOTICE);
; for use with Microchip PIC24 devices only. Not covered by the Apache License.
;
; Machine code of the 24 Microchip legacy-plib I2C functions exactly as they
; appear in the shipped firmware-20002.hex (PC 0x20C6-0x21B0). The shipped image
; was linked against an optimised libpPIC24Fxxx (legacy PIC24 peripheral lib,
; not the -O0 copy bundled with XC16 v1.24 for Linux). Linking this shim instead
; of the library lets us check that *everything else* rebuilds bit-identically.
; All code is position independent (PC-relative branches, absolute SFR addresses).

    .section .libperi_AckI2C2,code
    .global _AckI2C2
_AckI2C2:
    .pword 0xA9A216
    .pword 0xA88216
    .pword 0x060000

    .section .libperi_AckI2C3,code
    .global _AckI2C3
_AckI2C3:
    .pword 0xA9A276
    .pword 0xA88276
    .pword 0x060000

    .section .libperi_IdleI2C1,code
    .global _IdleI2C1
_IdleI2C1:
    .pword 0xAB0206
    .pword 0x3AFFFE
    .pword 0xAB2206
    .pword 0x3AFFFC
    .pword 0xAB4206
    .pword 0x3AFFFA
    .pword 0xAB6206
    .pword 0x3AFFF8
    .pword 0xAB8206
    .pword 0x3AFFF6
    .pword 0xABC209
    .pword 0x3AFFF4
    .pword 0x060000

    .section .libperi_IdleI2C2,code
    .global _IdleI2C2
_IdleI2C2:
    .pword 0xAB0216
    .pword 0x3AFFFE
    .pword 0xAB2216
    .pword 0x3AFFFC
    .pword 0xAB4216
    .pword 0x3AFFFA
    .pword 0xAB6216
    .pword 0x3AFFF8
    .pword 0xAB8216
    .pword 0x3AFFF6
    .pword 0xABC219
    .pword 0x3AFFF4
    .pword 0x060000

    .section .libperi_IdleI2C3,code
    .global _IdleI2C3
_IdleI2C3:
    .pword 0xAB0276
    .pword 0x3AFFFE
    .pword 0xAB2276
    .pword 0x3AFFFC
    .pword 0xAB4276
    .pword 0x3AFFFA
    .pword 0xAB6276
    .pword 0x3AFFF8
    .pword 0xAB8276
    .pword 0x3AFFF6
    .pword 0xABC279
    .pword 0x3AFFF4
    .pword 0x060000

    .section .libperi_MasterReadI2C1,code
    .global _MasterReadI2C1
_MasterReadI2C1:
    .pword 0xA86206
    .pword 0xAB6206
    .pword 0x3AFFFE
    .pword 0xA9C208
    .pword 0x801000
    .pword 0x060000

    .section .libperi_MasterReadI2C2,code
    .global _MasterReadI2C2
_MasterReadI2C2:
    .pword 0xA86216
    .pword 0xAB6216
    .pword 0x3AFFFE
    .pword 0xA9C218
    .pword 0x801080
    .pword 0x060000

    .section .libperi_MasterReadI2C3,code
    .global _MasterReadI2C3
_MasterReadI2C3:
    .pword 0xA86276
    .pword 0xAB6276
    .pword 0x3AFFFE
    .pword 0xA9C278
    .pword 0x801380
    .pword 0x060000

    .section .libperi_MasterWriteI2C1,code
    .global _MasterWriteI2C1
_MasterWriteI2C1:
    .pword 0x784080
    .pword 0xEB4000
    .pword 0xFB8081
    .pword 0x881011
    .pword 0xABE208
    .pword 0x320001
    .pword 0xEBC000
    .pword 0x060000

    .section .libperi_MasterWriteI2C2,code
    .global _MasterWriteI2C2
_MasterWriteI2C2:
    .pword 0x784080
    .pword 0xEB4000
    .pword 0xFB8081
    .pword 0x881091
    .pword 0xABE218
    .pword 0x320001
    .pword 0xEBC000
    .pword 0x060000

    .section .libperi_MasterWriteI2C3,code
    .global _MasterWriteI2C3
_MasterWriteI2C3:
    .pword 0x784080
    .pword 0xEB4000
    .pword 0xFB8081
    .pword 0x881391
    .pword 0xABE278
    .pword 0x320001
    .pword 0xEBC000
    .pword 0x060000

    .section .libperi_NotAckI2C1,code
    .global _NotAckI2C1
_NotAckI2C1:
    .pword 0xA8A206
    .pword 0xA88206
    .pword 0x060000

    .section .libperi_NotAckI2C2,code
    .global _NotAckI2C2
_NotAckI2C2:
    .pword 0xA8A216
    .pword 0xA88216
    .pword 0x060000

    .section .libperi_NotAckI2C3,code
    .global _NotAckI2C3
_NotAckI2C3:
    .pword 0xA8A276
    .pword 0xA88276
    .pword 0x060000

    .section .libperi_OpenI2C2,code
    .global _OpenI2C2
_OpenI2C2:
    .pword 0x8810A1
    .pword 0x8810B0
    .pword 0x060000

    .section .libperi_OpenI2C3,code
    .global _OpenI2C3
_OpenI2C3:
    .pword 0x8813A1
    .pword 0x8813B0
    .pword 0x060000

    .section .libperi_RestartI2C2,code
    .global _RestartI2C2
_RestartI2C2:
    .pword 0xA82216
    .pword 0x060000

    .section .libperi_RestartI2C3,code
    .global _RestartI2C3
_RestartI2C3:
    .pword 0xA82276
    .pword 0x060000

    .section .libperi_StartI2C1,code
    .global _StartI2C1
_StartI2C1:
    .pword 0xA80206
    .pword 0x060000

    .section .libperi_StartI2C2,code
    .global _StartI2C2
_StartI2C2:
    .pword 0xA80216
    .pword 0x060000

    .section .libperi_StartI2C3,code
    .global _StartI2C3
_StartI2C3:
    .pword 0xA80276
    .pword 0x060000

    .section .libperi_StopI2C1,code
    .global _StopI2C1
_StopI2C1:
    .pword 0xA84206
    .pword 0x060000

    .section .libperi_StopI2C2,code
    .global _StopI2C2
_StopI2C2:
    .pword 0xA84216
    .pword 0x060000

    .section .libperi_StopI2C3,code
    .global _StopI2C3
_StopI2C3:
    .pword 0xA84276
    .pword 0x060000
