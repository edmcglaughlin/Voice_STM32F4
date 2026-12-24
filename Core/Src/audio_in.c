/**
 * audio_in.c - PDM capture (I2S2 + DMA), PDM->PCM in ISR, frame signalling
 *
 * Clocking (set in main.c SystemClock_Config):
 *   PLLI2S: 1 MHz * N 213 / R 2 = 106.5 MHz I2SCLK
 *   I2S2 AudioFreq 32 kHz, 16-bit data / 16-bit frame -> BCLK 1.024 MHz
 *   1.024 MHz PDM / 64 = 16 kHz PCM
 *
 * Per 1 ms DMA half: 64 half-words of PDM in -> 16 PCM samples out.
 *
 * Frame signalling (moved here from the bare-metal main loop):
 *   After each 16-sample chunk the ISR checks whether writeCount has
 *   reached the end of the next analysis frame. If so it records that
 *   frame's end index and releases a binary semaphore. The pitch task
 *   acquires it and copies the frame. No polling anywhere.
 *
 * DMA cannot reach CCM RAM on the F407; keep these buffers in SRAM.
 */
#include "audio_in.h"
#include "pdm2pcm_glo.h"

#define PDM_DECIMATION          64U
#define PCM_PER_MS              (AUDIO_FS_HZ / 1000U)                   /* 16  */
#define PDM_HALFWORDS_PER_MS    ((PCM_PER_MS * PDM_DECIMATION) / 16U)   /* 64  */
#define DMA_BUF_LEN             (2U * PDM_HALFWORDS_PER_MS)             /* 128 */
#define RING_MASK               (AUDIO_RING_LEN - 1U)

#if (AUDIO_RING_LEN & RING_MASK) != 0
#error "AUDIO_RING_LEN must be a power of two"
#endif
#if ((AUDIO_FRAME_LEN % PCM_PER_MS) != 0) || ((AUDIO_HOP % PCM_PER_MS) != 0)
#error "Frame length and hop must be multiples of the 16-sample ISR chunk"
#endif
#if (AUDIO_FRAME_LEN + 1U) > AUDIO_RING_LEN
#error "Ring buffer must hold at least one frame plus one sample"
#endif

I2S_HandleTypeDef hi2s2;
DMA_HandleTypeDef hdma_spi2_rx;

static uint16_t pdmDmaBuf[DMA_BUF_LEN];
static uint16_t pdmSwapped[PDM_HALFWORDS_PER_MS];
static int16_t  pcmChunk[PCM_PER_MS];

static PDM_Filter_Handler_t pdmHandle;
static PDM_Filter_Config_t  pdmConfig;

static int16_t           ring[AUDIO_RING_LEN];
static volatile uint32_t writeCount;     /* total PCM samples written      */

static osSemaphoreId_t   s_frameSem;
static uint32_t          s_nextEnd;      /* ISR only: end of next frame    */
static volatile uint32_t s_readyEnd;     /* ISR -> task: end of ready frame */
static uint32_t          s_lastEnd;      /* task only: last frame consumed  */

volatile uint32_t g_audioErrors;
volatile uint32_t g_framesDropped;

static const osSemaphoreAttr_t s_frameSemAttr = { .name = "AudioFrame" };

/* ------------------------------------------------------------------ */
/* PDM2PCM filter                                                      */
/* ------------------------------------------------------------------ */
static int pdm_filter_init(void)
{
    /* ST PDM library requires the CRC clock, otherwise it outputs zeros */
    __HAL_RCC_CRC_CLK_ENABLE();
    CRC->CR = CRC_CR_RESET;     // ECM - Check this

    pdmHandle.bit_order        = PDM_FILTER_BIT_ORDER_LSB;
    pdmHandle.endianness       = PDM_FILTER_ENDIANNESS_LE;
    pdmHandle.high_pass_tap    = 2122358088;   /* ~0.9883 Q31, ~30 Hz DC block */
    pdmHandle.in_ptr_channels  = 1;
    pdmHandle.out_ptr_channels = 1;
    if (PDM_Filter_Init(&pdmHandle) != 0U) {
        return -1;
    }

    pdmConfig.decimation_factor     = PDM_FILTER_DEC_FACTOR_64;
    pdmConfig.output_samples_number = PCM_PER_MS;
    // ECM -- pdmConfig.mic_gain              = 24;
    pdmConfig.mic_gain              = 44;
    if (PDM_Filter_setConfig(&pdmHandle, &pdmConfig) != 0U) {
        return -2;
    }
    return 0;
}

/* ------------------------------------------------------------------ */
/* I2S2 + DMA                                                          */
/* ------------------------------------------------------------------ */
static int i2s2_init(void)
{
    hi2s2.Instance            = SPI2;
    hi2s2.Init.Mode           = I2S_MODE_MASTER_RX;
    hi2s2.Init.Standard       = I2S_STANDARD_LSB;
    hi2s2.Init.DataFormat     = I2S_DATAFORMAT_16B;
    hi2s2.Init.MCLKOutput     = I2S_MCLKOUTPUT_DISABLE;
    hi2s2.Init.AudioFreq      = 2U * AUDIO_FS_HZ;   /* 32 kHz -> 1.024 MHz BCLK */
    hi2s2.Init.CPOL           = I2S_CPOL_HIGH;
    hi2s2.Init.ClockSource    = I2S_CLOCK_PLL;
    hi2s2.Init.FullDuplexMode = I2S_FULLDUPLEXMODE_DISABLE;
    return (HAL_I2S_Init(&hi2s2) == HAL_OK) ? 0 : -1;
}

/* Keep only one copy if CubeMX also generates this (stm32f4xx_hal_msp.c) */
void HAL_I2S_MspInit(I2S_HandleTypeDef *hi2s)
{
    GPIO_InitTypeDef gpio = {0};

    if (hi2s->Instance != SPI2) {
        return;
    }

    __HAL_RCC_SPI2_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();

    gpio.Pin       = GPIO_PIN_10;             /* PB10 -> I2S2_CK */
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_NOPULL;
    gpio.Speed     = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF5_SPI2;
    HAL_GPIO_Init(GPIOB, &gpio);

    gpio.Pin       = GPIO_PIN_3;              /* PC3 -> I2S2_SD */
    HAL_GPIO_Init(GPIOC, &gpio);

    hdma_spi2_rx.Instance                 = DMA1_Stream3;
    hdma_spi2_rx.Init.Channel             = DMA_CHANNEL_0;
    hdma_spi2_rx.Init.Direction           = DMA_PERIPH_TO_MEMORY;
    hdma_spi2_rx.Init.PeriphInc           = DMA_PINC_DISABLE;
    hdma_spi2_rx.Init.MemInc              = DMA_MINC_ENABLE;
    hdma_spi2_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
    hdma_spi2_rx.Init.MemDataAlignment    = DMA_MDATAALIGN_HALFWORD;
    hdma_spi2_rx.Init.Mode                = DMA_CIRCULAR;
    hdma_spi2_rx.Init.Priority            = DMA_PRIORITY_HIGH;
    hdma_spi2_rx.Init.FIFOMode            = DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(&hdma_spi2_rx) != HAL_OK) {
        g_audioErrors++;
    }
    __HAL_LINKDMA(hi2s, hdmarx, hdma_spi2_rx);

    /* Above RTX's SVC/PendSV/SysTick (which RTX sets to lowest) */
    HAL_NVIC_SetPriority(DMA1_Stream3_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(DMA1_Stream3_IRQn);
}

void HAL_I2S_MspDeInit(I2S_HandleTypeDef *hi2s)
{
    if (hi2s->Instance != SPI2) {
        return;
    }
    __HAL_RCC_SPI2_CLK_DISABLE();
    HAL_GPIO_DeInit(GPIOB, GPIO_PIN_10);
    HAL_GPIO_DeInit(GPIOC, GPIO_PIN_3);
    HAL_DMA_DeInit(hi2s->hdmarx);
    HAL_NVIC_DisableIRQ(DMA1_Stream3_IRQn);
}

/* Keep only one copy if CubeMX also generates this (stm32f4xx_it.c) */
void DMA1_Stream3_IRQHandler(void)
{
    HAL_DMA_IRQHandler(&hdma_spi2_rx);
}

/* ------------------------------------------------------------------ */
/* ISR: 1 ms of PDM -> 16 PCM samples -> ring, then frame check        */
/* ------------------------------------------------------------------ */
static void process_pdm_half(const uint16_t *src)
{
    uint32_t i;
    uint32_t w;

    for (i = 0; i < PDM_HALFWORDS_PER_MS; i++) {
        pdmSwapped[i] = (uint16_t)__REV16(src[i]);
    }

    (void)PDM_Filter((uint8_t *)pdmSwapped, pcmChunk, &pdmHandle);

    w = writeCount;
    for (i = 0; i < PCM_PER_MS; i++) {
        ring[(w + i) & RING_MASK] = pcmChunk[i];
    }
    w += PCM_PER_MS;
    writeCount = w;                      /* publish after data is in place */

    /* Frame complete? (hop is a multiple of 16, so this hits exactly) */
    if ((int32_t)(w - s_nextEnd) >= 0) {
        s_readyEnd = s_nextEnd;
        s_nextEnd += AUDIO_HOP;

        /* Binary semaphore: if the task hasn't taken the previous token
         * yet, release fails -> the task is a frame behind. It will pick
         * up the newest frame via s_readyEnd when it gets there. */
        if (osSemaphoreRelease(s_frameSem) != osOK) {
            g_framesDropped++;
        }
    }
}

void HAL_I2S_RxHalfCpltCallback(I2S_HandleTypeDef *hi2s)
{
    if (hi2s->Instance == SPI2) {
        process_pdm_half(&pdmDmaBuf[0]);
    }
}

void HAL_I2S_RxCpltCallback(I2S_HandleTypeDef *hi2s)
{
    if (hi2s->Instance == SPI2) {
        process_pdm_half(&pdmDmaBuf[PDM_HALFWORDS_PER_MS]);
    }
}

void HAL_I2S_ErrorCallback(I2S_HandleTypeDef *hi2s)
{
    if (hi2s->Instance == SPI2) {
        g_audioErrors++;
    }
}

/* ------------------------------------------------------------------ */
/* Public API                                                          */
/* ------------------------------------------------------------------ */
int AudioIn_Init(void)
{
    writeCount      = 0;
    s_nextEnd       = AUDIO_FRAME_LEN;   /* first frame once window is full */
    s_readyEnd      = 0;
    s_lastEnd       = 0;
    g_audioErrors   = 0;
    g_framesDropped = 0;

    s_frameSem = osSemaphoreNew(1U, 0U, &s_frameSemAttr);   /* binary, empty */
    if (s_frameSem == NULL) {
        return -1;
    }
    if (pdm_filter_init() != 0) {
        return -2;
    }
    if (i2s2_init() != 0) {
        return -3;
    }
    return 0;
}

int AudioIn_Start(void)
{
    return (HAL_I2S_Receive_DMA(&hi2s2, pdmDmaBuf, DMA_BUF_LEN) == HAL_OK) ? 0 : -1;
}

void AudioIn_Stop(void)
{
    (void)HAL_I2S_DMAStop(&hi2s2);
}

int AudioIn_WaitFrame(float *dst, uint32_t timeoutMs)
{
    const float scale = 1.0f / 32768.0f;
    uint32_t ticks = (timeoutMs * osKernelGetTickFreq()) / 1000U;
    uint32_t end, start, i;

    if (osSemaphoreAcquire(s_frameSem, ticks) != osOK) {
        return AUDIO_TIMEOUT;
    }

    end = s_readyEnd;            /* 32-bit read is atomic */
    if (end == s_lastEnd) {
        return AUDIO_DUPLICATE;  /* ISR advanced and re-released mid-read */
    }
    s_lastEnd = end;

    start = end - AUDIO_FRAME_LEN;
    for (i = 0; i < AUDIO_FRAME_LEN; i++) {
        dst[i] = (float)ring[(start + i) & RING_MASK] * scale;
    }

    /* Was the start of the frame overwritten while we were copying? */
    if ((writeCount - end) > (AUDIO_RING_LEN - AUDIO_FRAME_LEN)) {
        g_framesDropped++;
        return AUDIO_OVERRUN;
    }
    return AUDIO_OK;
}

int AudioIn_WaitFrameI16(int16_t *dst, uint32_t timeoutMs)
{
    uint32_t ticks = (timeoutMs * osKernelGetTickFreq()) / 1000U;
    uint32_t end, start, i;

    if (osSemaphoreAcquire(s_frameSem, ticks) != osOK) {
        return AUDIO_TIMEOUT;
    }

    end = s_readyEnd;            /* 32-bit read is atomic */
    if (end == s_lastEnd) {
        return AUDIO_DUPLICATE;
    }
    /* Count frames skipped because this thread was late (binary semaphore
     * only remembers one). s_lastEnd == 0 means "first frame". */
    if ((s_lastEnd != 0U) && ((end - s_lastEnd) > AUDIO_HOP)) {
        g_framesDropped += ((end - s_lastEnd) / AUDIO_HOP) - 1U;
    }
    s_lastEnd = end;

    /* One sample of history before the frame. The very first frame starts
     * at ring index 0, where "previous" is the (zeroed) last ring slot. */
    start = end - AUDIO_FRAME_LEN - 1U;
    for (i = 0; i <= AUDIO_FRAME_LEN; i++) {
        dst[i] = ring[(start + i) & RING_MASK];
    }

    if ((writeCount - end) > (AUDIO_RING_LEN - AUDIO_FRAME_LEN - 1U)) {
        g_framesDropped++;
        return AUDIO_OVERRUN;
    }
    return AUDIO_OK;
}
