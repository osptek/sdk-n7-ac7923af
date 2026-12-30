#ifndef DEMO_PCM_H
#define DEMO_PCM_H

#include "generic/typedef.h"

/* app_main 调用一次，之后从普通任务提交只读 PCM。每帧为两个 s16（左、右）。
 * 0 表示已接受；忙时返回 -EBUSY。缓冲区须保持有效直到 demo_pcm_busy() 为 0。 */
int demo_pcm_init(void);
int demo_pcm_play(const s16 *samples, u32 frames);
int demo_pcm_busy(void);
int demo_pcm_play_poweron(void);

#endif
