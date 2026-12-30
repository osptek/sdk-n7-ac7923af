#include "app_config.h"
#if TCFG_DEMO_PCM_ENABLE

#include "demo_pcm.h"
#include "system/includes.h"
#include "device/device.h"
#include "device/gpio.h"
#include "device/iic.h"
#include "asm/dcache.h"
#include "audio_link.h"
#include "media/cpu/wl83/asm/audio_common.h"

/* Standalone demo links the SDK audio clock driver without JLStream. */
const char log_tag_const_i_AUD_COM = 1;

#define DAC_WRITE       (0x30 << 1)
#define PCM_PATH        0x090003
#define POWER_DOWN      0x020000
#define XTAL_STATUS     0x0f0000
#define XTAL_READY      BIT(4)
#define DMA_FRAMES      2048u    /* 42.7 ms, one stereo S16 frame per DMA word */

extern const u8 demo_poweron_start[], demo_poweron_end[];
static OS_SEM wake;
static DEFINE_SPINLOCK(request_lock);
static DEFINE_SPINLOCK(alink_lock);
static const s16 *pending_samples;
static u32 pending_frames;
static u8 ready;

/* ALINK uses these hooks in its common IRQ handler. This TX client polls SHN. */
void audio_alink_lock(u8 module)
{
    spin_lock(&alink_lock);
}

void audio_alink_unlock(u8 module)
{
    spin_unlock(&alink_lock);
}

/* A control word has three address bytes, one pad byte and one data byte.
 * Reads use a repeated START and discard the first returned byte. */
static int dac_reg(void *bus, u32 reg, u8 *value, int read)
{
    u8 pad;
    dev_ioctl(bus, IOCTL_IIC_START, 0);  /* lock IIC for the whole transfer */
    int err = dev_ioctl(bus, IOCTL_IIC_TX_BYTE_WITH_START_BIT, DAC_WRITE);
    for (int shift = 16; shift >= 0 && !err; shift -= 8) {
        err = dev_ioctl(bus, IOCTL_IIC_TX_BYTE, (reg >> shift) & 0xff);
    }
    if (!err && read) {
        err = dev_ioctl(bus, IOCTL_IIC_TX_BYTE_WITH_START_BIT, DAC_WRITE | 1) ||
              dev_ioctl(bus, IOCTL_IIC_RX_BYTE_WITH_ACK, (u32)&pad) ||
              dev_ioctl(bus, IOCTL_IIC_RX_BYTE_WITH_STOP_BIT, (u32)value);
    } else if (!err) {
        err = dev_ioctl(bus, IOCTL_IIC_TX_BYTE, 0) ||
              dev_ioctl(bus, IOCTL_IIC_TX_BYTE_WITH_STOP_BIT, *value);
    }
    dev_ioctl(bus, IOCTL_IIC_STOP, 0);
    if (err) {
        printf("[demo_pcm] IIC1 register %06x failed\n", reg);
        return -EIO;
    }
    return 0;
}

static int dac_write(void *bus, u32 reg, u8 value)
{
    return dac_reg(bus, reg, &value, 0);
}

/* N7 板上 24.576 MHz 参考时钟需要启用 CS43131 的晶振电路。
 * 状态寄存器读后清零，先清旧事件，再等本次上电的就绪位。 */
static int dac_start_clock(void *bus)
{
    u8 status;
    if (dac_write(bus, 0x020052, 0x04) || dac_reg(bus, XTAL_STATUS, &status, 1) ||
        dac_write(bus, 0x0f0010, 0xe7) || dac_write(bus, POWER_DOWN, 0xf6)) {
        return -EIO;
    }
    u32 start = timer_get_ms();
    do {
        os_time_dly(1);
        if (dac_reg(bus, XTAL_STATUS, &status, 1)) {
            return -EIO;
        }
        if (status & XTAL_READY) {
            return dac_write(bus, 0x010006, 0x00);  /* 24.576 MHz direct, PLL off */
        }
    } while (timer_get_ms() - start < 150);
    puts("[demo_pcm] CS43131 XTAL ready timeout\n");
    return -ETIMEDOUT;
}

static int dac_prepare(void *bus)
{
    /* CS43131 DS1155F2, ASP slave and headphone PCM power-up (example 5-5).
     * Keep the 24.576 MHz reference running throughout PCM playback. */
    static const struct { u32 reg; u8 value; } setup[] = {
        {0x01000b, 0x02}, {0x01000c, 0x06},     /* 48 kHz, 16-bit slots */
        {0x040014, 15},   {0x040016, 31},       /* LRCK high time and period - 1 */
        {0x040018, 0x0c}, {0x040019, 0x0a},     /* clock inputs, Philips I2S */
        {0x05000a, 0x05}, {0x05000b, 0x0d},     /* enable left and right, 16-bit */
        {0x090001, 48},   {0x090002, 48},       /* fixed -24 dB, both channels */
        {PCM_PATH, 0xe3}, {0x0b0000, 0x1e}, {0x080000, 0x30},
        {0x01000d, 0x02},
        {0x010010, 0x99}, {0x080032, 0x20},     /* headphone power-up sequence */
        {POWER_DOWN, 0xb6}, {POWER_DOWN, 0xa6},
    };
    u8 id[3];
    gpio_direction_output(TCFG_DEMO_PCM_RESET, 0);
    os_time_dly(5);
    gpio_direction_output(TCFG_DEMO_PCM_RESET, 1);
    os_time_dly(5);
    for (unsigned i = 0; i < sizeof(id); ++i) {
        if (dac_reg(bus, 0x010000 + i, &id[i], 1)) {
            return -EIO;
        }
    }
    if (id[0] != 0x43 || id[1] != 0x13 || (id[2] >> 4) != 1) {
        printf("[demo_pcm] unexpected DAC ID %02x %02x %02x\n", id[0], id[1], id[2]);
        return -ENODEV;
    }
    int err = dac_start_clock(bus);
    if (err) {
        return err;
    }
    os_time_dly(1);
    for (unsigned i = 0; i < ARRAY_SIZE(setup); ++i) {
        if (dac_write(bus, setup[i].reg, setup[i].value)) {
            return -EIO;
        }
    }
    os_time_dly(2);  /* datasheet requires at least 12 ms */
    return dac_write(bus, 0x080032, 0) || dac_write(bus, 0x010010, 0) ? -EIO : 0;
}

static int send_frames(void *ch, const s16 *pcm, u32 frames)
{
    u32 *ring = (u32 *)alink_get_addr(ch);
    u32 last_progress = timer_get_ms();
    while (frames) {
        u32 free_frames = alink_get_shn(ch);
        u32 offset = alink_get_swptr(ch);
        if (offset >= DMA_FRAMES || free_frames > DMA_FRAMES) {
            return -EIO;
        }
        u32 count = MIN(frames, MIN(free_frames, DMA_FRAMES - offset));
        if (!count) {
            if (timer_get_ms() - last_progress > 250) {
                return -ETIMEDOUT;
            }
            os_time_dly(1);
            continue;
        }
        memcpy(ring + offset, pcm, count * 4);
        DcuFlushRegion(ring + offset, count * 4);
        alink_set_shn(ch, count);
        pcm += count * 2;
        frames -= count;
        last_progress = timer_get_ms();
    }
    /* ALINK reserves one FIFO word. Wait for the tail to reach the output. */
    while (alink_get_shn(ch) < DMA_FRAMES - 1) {
        if (timer_get_ms() - last_progress > 250) {
            return -ETIMEDOUT;
        }
        os_time_dly(1);
    }
    os_time_dly(1);
    return 0;
}

static int play_clip(const s16 *pcm, u32 frames)
{
    ALINK_PARM cfg = {
        .module = ALINK0, .da2sync_ch = 0xff, .role = ALINK_ROLE_MASTER,
        .mclk_io = ALINK_CLK_OUPUT_DISABLE, .sclk_io = TCFG_DEMO_PCM_BCLK,
        .lrclk_io = TCFG_DEMO_PCM_LRCLK, .mode = ALINK_MD_IIS,
        .clk_mode = ALINK_CLK_FALL_UPDATE_RAISE_SAMPLE, .bitwide = ALINK_LEN_16BIT,
        .sclk_per_frame = ALINK_FRAME_32SCLK, .sample_rate = ALINK_SR_48000,
        .buf_mode = ALINK_BUF_CIRCLE, .dma_len = DMA_FRAMES * 4,
    };
    struct alnk_hw_ch tx = { .dir = ALINK_DIR_TX, .data_io = TCFG_DEMO_PCM_DOUT };
    void *iis = NULL;
    void *ch = NULL;
    void *bus = dev_open("iic1", NULL);
    if (!bus) {
        return -ENODEV;
    }
    int err = dac_prepare(bus);
    if (err) {
        goto done;
    }
    iis = alink_init(&cfg);
    ch = alink_channel_init_base(iis, &tx, ALINK_CH0);
    if (!ch) {
        err = -ENOMEM;
        goto done;
    }
    err = alink_start(iis);
    if (!err) {
        err = dac_write(bus, PCM_PATH, 0xe0);
    }
    if (!err) {
        err = send_frames(ch, pcm, frames);
    }
    if (dac_write(bus, PCM_PATH, 0xe3)) {
        err = -EIO;
    }
    os_time_dly(2);
done:
    gpio_direction_output(TCFG_DEMO_PCM_RESET, 0);
    if (iis) {
        alink_uninit(iis, ch);
    }
    dev_close(bus);
    return err;
}

static void playback_task(void *unused)
{
    for (;;) {
        os_sem_pend(&wake, 0);
        spin_lock(&request_lock);
        const s16 *samples = pending_samples;
        u32 frames = pending_frames;
        spin_unlock(&request_lock);
        int err = play_clip(samples, frames);
        if (err) {
            printf("[demo_pcm] playback failed: %d\n", err);
        } else {
            printf("[demo_pcm] played %u stereo frames at 48000 Hz\n", (unsigned)frames);
        }
        spin_lock(&request_lock);
        pending_samples = NULL;
        spin_unlock(&request_lock);
    }
}

int demo_pcm_init(void)
{
    gpio_direction_output(TCFG_DEMO_PCM_RESET, 0);
    if (os_sem_create(&wake, 0)) {
        return -ENOMEM;
    }
    int err = thread_fork("demo_pcm", 18, 1024, 0, NULL, playback_task, NULL);
    if (err) {
        os_sem_del(&wake, 0);
        return err;
    }
    /* Open the AC792 audio domain before the first ALINK register access. */
    audio_common_param_t params = { .clock_mode = AUDIO_COMMON_CLK_DIF_XOSC };
    audio_common_init(&params);
    audio_common_clock_open();
    ready = 1;
    return 0;
}

int demo_pcm_busy(void)
{
    spin_lock(&request_lock);
    int busy = pending_samples != NULL;
    spin_unlock(&request_lock);
    return busy;
}

int demo_pcm_play(const s16 *samples, u32 frames)
{
    if (!samples || !frames || frames > 0x3fffffffu) {
        return -EINVAL;
    }
    if (!ready) {
        return -ENODEV;
    }
    spin_lock(&request_lock);
    if (pending_samples) {
        spin_unlock(&request_lock);
        return -EBUSY;
    }
    pending_samples = samples;
    pending_frames = frames;
    spin_unlock(&request_lock);
    os_sem_post(&wake);
    return 0;
}

int demo_pcm_play_poweron(void)
{
    u32 bytes = (u32)demo_poweron_end - (u32)demo_poweron_start;
    return demo_pcm_play((const s16 *)demo_poweron_start, bytes / 4);
}
#endif
