#include "board_config.h"
#if TCFG_DEMO_PCM_ENABLE
    .section .rodata.demo_poweron,"a"
    .balign 4
    .global demo_poweron_start
    .global demo_poweron_end
demo_poweron_start:
    .incbin "../../assets/poweron_48k_s16le.pcm"
demo_poweron_end:
#endif
