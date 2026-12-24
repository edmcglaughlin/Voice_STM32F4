/**
 * audio_in.h - MP45DT02 PDM microphone capture on STM32F4-DISC1 (RTX5)
 *
 * I2S2 master-receive clocks the mic at 1.024 MHz (PB10 = CLK, PC3 = DOUT).
 * DMA1 Stream3 / Channel 0 fills a circular ping-pong buffer. Each half
 * (1 ms) is converted in the DMA ISR by ST PDM2PCM (decimation 64) into
 * 16 PCM samples @ 16 kHz and appended to a ring buffer.
 *
 * The ISR also decides when a new analysis frame is complete (every
 * AUDIO_HOP samples) and releases a semaphore; the pitch task blocks in
 * AudioIn_WaitFrame() until then.
 */
#ifndef AUDIO_IN_H
#define AUDIO_IN_H

#include <stdint.h>
#include "stm32f4xx_hal.h"
#include "cmsis_os2.h"

/* Frame/hop defaults are for keyword spotting (25 ms frame, 10 ms hop).
 * The pitch detector used 2048/1024: build that project with
 * -DAUDIO_FRAME_LEN=2048U -DAUDIO_HOP=1024U, or change the defaults here. */
#define AUDIO_FS_HZ       16000U   /* PCM output sample rate                 */
#ifndef AUDIO_RING_LEN
#define AUDIO_RING_LEN    4096U    /* PCM ring length, power of 2            */
#endif
#ifndef AUDIO_FRAME_LEN
#define AUDIO_FRAME_LEN   400U     /* analysis frame: 25 ms                  */
#endif
#ifndef AUDIO_HOP
#define AUDIO_HOP         160U     /* new frame every 160 samples = 10 ms    */
#endif

#define AUDIO_OK           0
#define AUDIO_TIMEOUT     (-1)     /* no frame within timeout                */
#define AUDIO_OVERRUN     (-2)     /* frame overwritten before it was copied */
#define AUDIO_DUPLICATE   (-3)     /* frame already processed                */

extern I2S_HandleTypeDef hi2s2;
extern DMA_HandleTypeDef hdma_spi2_rx;

/* Call after osKernelInitialize() (creates the frame semaphore). 0 = OK */
int  AudioIn_Init(void);

/* Start circular DMA. Call after the consuming thread exists.  0 = OK */
int  AudioIn_Start(void);
void AudioIn_Stop(void);

/* Thread context only. Blocks until a new frame is ready, then copies
 * AUDIO_FRAME_LEN samples (float, -1..1) into dst. */
int  AudioIn_WaitFrame(float *dst, uint32_t timeoutMs);

/* Thread context only. Same as AudioIn_WaitFrame, but copies raw int16 PCM
 * (no scaling) and one extra sample of history:
 *   dst[0]                     = sample just before the frame (for pre-emphasis)
 *   dst[1 .. AUDIO_FRAME_LEN]  = the frame
 * dst must hold AUDIO_FRAME_LEN + 1 samples. Frames the caller fell behind
 * on are added to g_framesDropped. */
int  AudioIn_WaitFrameI16(int16_t *dst, uint32_t timeoutMs);

extern volatile uint32_t g_audioErrors;     /* I2S/DMA errors                */
extern volatile uint32_t g_framesDropped;   /* frames the task didn't keep up with */

#endif /* AUDIO_IN_H */
