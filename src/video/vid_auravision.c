/*
 * 86Box    A hypervisor and IBM PC system emulator that specializes in
 *          running old operating systems and software designed for IBM
 *          PC systems and compatibles from 1981 through fairly recent
 *          system designs based on the PCI bus.
 *
 *          This file is part of the 86Box distribution.
 *
 *          AuraVision VxP500 family video processor: takes a video
 *          decoder's fields, crops and scales them into its own memory, and
 *          zooms the picture into a window of the display its host card's
 *          analog RGB passes through, wherever the display shows the key
 *          colour.
 *
 *          No databook is public. The registers follow the GPL drivers for
 *          the VxP524, a later PCI member of the family:
 *            dxr2-driver 1.0.4, sysinclude/vxp524.h and vxp524/highlevel.c
 *            avvxp 0.5.1, vxp524.c
 */
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <wchar.h>
#include <86box/86box.h>
#include <86box/device.h>
#include <86box/i2c.h>
#include <86box/plat.h>
#include <86box/video.h>
#include <86box/vid_auravision.h>
#include <86box/vid_video_input.h>

#define AV_ID             0x00 /* 02h, 01h */
#define AV_REVISION       0x01
#define AV_MEM_CTRL       0x14
#define AV_CLK_COUNT      0x27
#define AV_CLK_CTRL       0x28
#define AV_READ_CTRL      0x30
#define AV_I2C            0x34
#define AV_INPUT_CFG_A    0x38
#define AV_INPUT_CFG_B    0x39
#define AV_SRC_WIDTH      0x3a /* of a picture from the host, less one */
#define AV_SRC_HEIGHT     0x3c
#define AV_CROP_LEFT      0x40
#define AV_CROP_RIGHT     0x44
#define AV_CROP_TOP       0x48
#define AV_CROP_BOTTOM    0x4c
#define AV_SCALE_X        0x54
#define AV_SCALE_Y        0x5b
#define AV_LUT_ADDR       0x5d
#define AV_LUT_LUMA       0x5e
#define AV_LUT_CHROMA     0x5f
#define AV_INTR_MASK      0x60
#define AV_INTR_STATUS    0x61
#define AV_CAPTURE_CTRL   0x80
#define AV_CAPTURE_WIDTH  0x84 /* 32-bit units less one */
#define AV_CAPTURE_HEIGHT 0x86 /* lines less one */
#define AV_DISP_CTRL      0x92
#define AV_VGA_CTRL_A     0x94
#define AV_VGA_CTRL_B     0x95
#define AV_OUT_CTRL_A     0x96
#define AV_OUT_CTRL_B     0x97
#define AV_VGA_CTRL_C     0x98
#define AV_VP_START       0xa0
#define AV_VP_WIDTH       0xa4
#define AV_VP_HEIGHT      0xa6
#define AV_VP_HIGH        0xa7
#define AV_VP_ORIGIN_Y    0xa8
#define AV_VP_ORIGIN_X    0xaa
#define AV_VP_ORIGIN_H    0xab
#define AV_WIN_LEFT       0xb0
#define AV_WIN_RIGHT      0xb4
#define AV_WIN_X_HIGH     0xb5
#define AV_WIN_TOP        0xb8
#define AV_WIN_BOTTOM     0xbc
#define AV_WIN_Y_HIGH     0xbd
#define AV_ZOOM_Y         0xc0
#define AV_ZOOM_X         0xc4
#define AV_HCOUNT_LOW     0xd0
#define AV_HCOUNT_HIGH    0xd1
#define AV_STATUS2        0xd3

#define AV_MEM_ENABLE     0x80 /* 14h: host frame-buffer window enable */
#define AV_I2C_SCL        0x03 /* level, released */
#define AV_I2C_SDA        0x0c
#define AV_I2C_SCL_IN     0x10
#define AV_I2C_SDA_IN     0x20
#define AV_INPUT_RESET    0x10
#define AV_INPUT_ENABLE   0x08 /* from the video decoder; the driver clears it to freeze */
#define AV_INPUT_422      0x10 /* memory holds 4:2:2, or else 4:1:1 */
#define AV_INPUT_SIGNED   0x20 /* 39h: chroma stored as two's-complement signed */
#define AV_CLK_MEMORY     0x40 /* the memory clock, not the display's */
#define AV_CLK_START      0x20
#define AV_CLK_DONE       0x80
#define AV_READ_RESET     0x80 /* 30h: pulsed before the picture is read */
#define AV_INTR_FIELD0    0x01 /* 61h: input video field 0 / VSync */
#define AV_INTR_FIELD1    0x02 /* 61h: input video field 1 / VSync */
#define AV_INTR_CAPTURE   0x10 /* 61h: a field was captured */
#define AV_CAPTURE_ON     0x01
#define AV_CAPTURE_OFF    0x02
#define AV_DISP_WINDOW    0x04
#define AV_VGA_DIV_EN     0x20 /* 95h: VCLK prescaler enable; bits 4:3 select /1../4 */
#define AV_VGAC_DIV2      0x80 /* 98h: /2 horizontal output counter (45..101 MHz) */
#define AV_OUTA_ZOOM_X    0x02
#define AV_OUTA_SMOOTH_X  0x04
#define AV_OUTB_ZOOM_Y    0x01
#define AV_OUTB_SMOOTH_Y  0x02
#define AV_OUTB_ENABLE    0x20
#define AV_OUTB_RESET     0x40
#define AV_STATUS2_VSYNC  0x02 /* D3h bit 1: VGA vertical retrace */

#define AV_REF_CLOCK_HZ   66000000ULL /* what 27h/28h measure the display's clock against */
#define AV_MEM_COUNT      257         /* HACK: not a measurement, just the 60 MHz the driver expects */

#define AV_STORE_W        1024
#define AV_STORE_H        512

/* Input counts run from the decoder's sync, the picture starting after its
   blanking: GVMTV.INI [AcqCrop] takes samples 49-687 and lines 12-252 for the
   640 x 240 of an NTSC field. */
#define AV_INPUT_LEFT     48
#define AV_INPUT_TOP      12

/* HACK: dots from the display's sync that the chip has not counted when a
   pixel leaves it. Fitted to the default window positions in GVMTV.INI, not
   measured, and really two delays in one: about 4 clocks of this chip, and the
   graphics card's own, which changes with the card and its colour depth. The
   sum is about right for a Cirrus Logic GD543x in 256 colours; in 16-bit
   colour the picture is some dots off and the key colour shows at one edge.
   The graphics card's part belongs in its own code, once it is known.
   Not the align delay at 9Fh: the driver sets that to 9 and then to 1 before
   it shows the picture, which would move it 8 dots to the left. */
#define AV_OUTPUT_DELAY   11

struct auravision_t {
    uint8_t    regs[256];
    uint8_t    luma[256];
    uint8_t    chroma[256];
    void      *i2c;
    monitor_t *monitor;

    auravision_irq_t irq_cb;
    void            *irq_priv;
    bool             irq_active;
    uint8_t          field_parity;
    bool             vp_origin_valid;

    int      dots;      /* per display line, from the host card's PLL */
    int      key;       /* red, green and blue in bits 2-0; >= 8 always; -1 none */
    uint64_t vsync_us;  /* the display's last vertical sync */
    uint64_t frame_us;

    uint32_t  read_pos; /* in the captured picture, 16-bit words */
    uint32_t  write_pos; /* in a picture from the host */
    uint8_t  *host;
    int       host_w;
    int       host_h;

    int     store_w;
    int     store_h;
    uint8_t store[AV_STORE_H][AV_STORE_W * 2]; /* YUYV */

    /* What the display had where the window is now. */
    int       saved_x, saved_y, saved_w, saved_h;
    size_t    saved_size;
    uint32_t *saved;
};

/* 10-bit input counts, low byte first. */
static int
av_count(const auravision_t *dev, uint8_t reg)
{
    return dev->regs[reg] | ((dev->regs[reg + 1] & 0x03) << 8);
}

/* 11-bit horizontal window edge (3 high bits in B5h[7:5] or B5h[2:0]). */
static int
av_x_edge(const auravision_t *dev, uint8_t reg, uint8_t high, int shift)
{
    return dev->regs[reg] | (((dev->regs[high] >> shift) & 0x07) << 8);
}

/* 10-bit vertical window edge (2 high bits in BDh[7:6] or BDh[1:0]). */
static int
av_y_edge(const auravision_t *dev, uint8_t reg, uint8_t high, int shift)
{
    return dev->regs[reg] | (((dev->regs[high] >> shift) & 0x03) << 8);
}

static int
av_zoom(const auravision_t *dev, uint8_t reg)
{
    return dev->regs[reg] | ((dev->regs[reg + 1] & 0x07) << 8);
}

/* --- Display timing ------------------------------------------------------ */

/* A frame is presented as its vertical sync starts. */
static void
av_vsync(auravision_t *dev)
{
    const uint64_t now = video_input_get_emu_time_us();

    if (dev->vsync_us && (now > dev->vsync_us))
        dev->frame_us = now - dev->vsync_us;
    dev->vsync_us = now;
}

/* HACK: 3 lines from when a frame is presented, whatever the length of the
   display's own pulse. */
bool
auravision_in_vsync(const auravision_t *dev)
{
    const int lines = dev->monitor ? dev->monitor->mon_total_lines : 0;

    if (!dev->vsync_us || (lines <= 0))
        return false;
    return (video_input_get_emu_time_us() - dev->vsync_us) < ((3 * dev->frame_us) / (unsigned) lines + 1);
}

uint64_t
auravision_frame_us(const auravision_t *dev)
{
    return dev->frame_us;
}

void
auravision_set_dots(auravision_t *dev, int dots)
{
    dev->dots = dots;
}

void
auravision_set_key(auravision_t *dev, int key)
{
    dev->key = key;
}

static void
av_update_irq(auravision_t *dev)
{
    const bool active = !!(dev->regs[AV_INTR_MASK] & dev->regs[AV_INTR_STATUS]);

    if (active != dev->irq_active) {
        dev->irq_active = active;
        if (dev->irq_cb)
            dev->irq_cb(dev->irq_priv, active);
    }
}

void
auravision_set_irq(auravision_t *dev, auravision_irq_t irq, void *priv)
{
    dev->irq_cb   = irq;
    dev->irq_priv = priv;
    if (irq)
        irq(priv, dev->irq_active);
}

bool
auravision_mem_enabled(const auravision_t *dev)
{
    return !!(dev->regs[AV_MEM_CTRL] & AV_MEM_ENABLE);
}

/* Dots of the display per clock of the chip's display side: 95h bit 5 enables
   the VCLK prescaler with bits 4:3 selecting /1, /2, /3 or /4; 98h bit 7
   enables /2 horizontal clocking (the driver uses it from 45 to 101 MHz). */
static int
av_dots_per_clock(const auravision_t *dev)
{
    const int pre = (dev->regs[AV_VGA_CTRL_B] & AV_VGA_DIV_EN)
                        ? (((dev->regs[AV_VGA_CTRL_B] >> 3) & 3) + 1)
                        : 1;

    return pre * ((dev->regs[AV_VGA_CTRL_C] & AV_VGAC_DIV2) ? 2 : 1);
}

static int
av_hcount(const auravision_t *dev)
{
    const int div = av_dots_per_clock(dev);

    return (dev->dots >= div) ? (dev->dots / div - 1) : 0;
}

/* 11-bit clock period counter in 27h (low 8 bits) and 28h[2:0] (high 3 bits).
   I-O DATA's driver takes the clock for 256 * reference / (count - 1), the
   reference being 66 MHz for the display's clock (28h bit 6 clear) and 60 MHz
   for the memory's. */
static uint16_t
av_clock_count(const auravision_t *dev)
{
    if (dev->regs[AV_CLK_CTRL] & AV_CLK_MEMORY) {
        return AV_MEM_COUNT;
    }
    if (!dev->monitor || !dev->frame_us || (dev->dots <= 0) || (dev->monitor->mon_total_lines <= 0))
        return 0x7ff;

    const uint64_t denom = (uint64_t) dev->dots * (uint64_t) dev->monitor->mon_total_lines * 1000000ULL;
    const uint64_t numer = 256ULL * AV_REF_CLOCK_HZ * dev->frame_us * (uint64_t) av_dots_per_clock(dev);
    uint64_t       raw   = (numer + denom / 2) / denom + 1;

    if (raw < 2)
        raw = 2;
    if (raw > 0x7ff)
        raw = 0x7ff;
    return (uint16_t) raw;
}

/* --- Registers ----------------------------------------------------------- */

uint8_t
auravision_read(auravision_t *dev, uint8_t reg)
{
    switch (reg) {
        case AV_I2C:
            return (dev->regs[reg] & ~(AV_I2C_SCL_IN | AV_I2C_SDA_IN)) |
                   (i2c_gpio_get_scl(dev->i2c) ? AV_I2C_SCL_IN : 0) |
                   (i2c_gpio_get_sda(dev->i2c) ? AV_I2C_SDA_IN : 0);
        case AV_ID:
            return 0x02;
        case AV_REVISION:
            return 0x01;
        case AV_CLK_COUNT:
            return (uint8_t) (av_clock_count(dev) & 0xff);
        case AV_CLK_CTRL:
            if (dev->regs[reg] & AV_CLK_START)
                return dev->regs[reg] & 0xf8;
            return (uint8_t) ((dev->regs[reg] & 0x78) | AV_CLK_DONE | ((av_clock_count(dev) >> 8) & 0x07));
        case AV_HCOUNT_LOW:
            return av_hcount(dev) & 0xff;
        case AV_HCOUNT_HIGH:
            return (av_hcount(dev) >> 8) & 0x07;
        case AV_STATUS2:
            return auravision_in_vsync(dev) ? AV_STATUS2_VSYNC : 0x00;
        case AV_LUT_LUMA:
            return dev->luma[dev->regs[AV_LUT_ADDR]];
        case AV_LUT_CHROMA:
            return dev->chroma[dev->regs[AV_LUT_ADDR]];
        default:
            return dev->regs[reg];
    }
}

void
auravision_write(auravision_t *dev, uint8_t reg, uint8_t val)
{
    dev->regs[reg] = val;
    switch (reg) {
        case AV_I2C:
            i2c_gpio_set(dev->i2c, !!(val & AV_I2C_SCL), !!(val & AV_I2C_SDA));
            break;
        case AV_READ_CTRL:
            if (val & AV_READ_RESET)
                dev->read_pos = dev->write_pos = 0;
            break;
        case AV_LUT_LUMA:
            dev->luma[dev->regs[AV_LUT_ADDR]] = val;
            break;
        case AV_LUT_CHROMA:
            dev->chroma[dev->regs[AV_LUT_ADDR]] = val;
            break;
        case AV_INTR_MASK:
        case AV_INTR_STATUS:
            av_update_irq(dev);
            break;
        case AV_VP_ORIGIN_Y:
        case AV_VP_ORIGIN_X:
        case AV_VP_ORIGIN_H:
            dev->vp_origin_valid = true;
            break;
        default:
            break;
    }
}

/* --- Capture ------------------------------------------------------------- */

/* The stored picture, line by line: luma in the low byte, Cb and Cr in turn in
   the high one. Register 39h bit 5 selects two's-complement signed chroma. The
   driver reads a line more than it sets up; repeat the last line there. */
uint16_t
auravision_read_data(auravision_t *dev)
{
    const uint32_t width = (av_count(dev, AV_CAPTURE_WIDTH) + 1) * 2;
    const int      cap_h = av_count(dev, AV_CAPTURE_HEIGHT);
    const int      max_h = (cap_h > 0 && (cap_h + 1) < dev->store_h) ? (cap_h + 1) : dev->store_h;
    int            x     = (int) (dev->read_pos % width);
    int            y     = (int) (dev->read_pos / width);
    const uint8_t  sign  = (dev->regs[AV_INPUT_CFG_B] & AV_INPUT_SIGNED) ? 0x80 : 0x00;

    if ((dev->store_w < 2) || (max_h < 1))
        return (uint16_t) (((0x80 ^ sign) << 8) | 0x10);
    dev->read_pos++;
    if (x >= dev->store_w)
        x = dev->store_w - 2 + (x & 1);
    if (y >= max_h)
        y = max_h - 1;
    return (uint16_t) (dev->store[y][x * 2] | ((dev->store[y][x * 2 + 1] ^ sign) << 8));
}

void
auravision_field_end(auravision_t *dev)
{
    dev->regs[AV_INTR_STATUS] |= dev->field_parity ? AV_INTR_FIELD1 : AV_INTR_FIELD0;
    dev->field_parity ^= 1;
    if ((dev->regs[AV_CAPTURE_CTRL] & (AV_CAPTURE_ON | AV_CAPTURE_OFF)) == AV_CAPTURE_ON)
        dev->regs[AV_INTR_STATUS] |= AV_INTR_CAPTURE;
    av_update_irq(dev);
}

/* --- Input --------------------------------------------------------------- */

/* Crops and scales a picture into memory. blank_x and blank_y: what the input
   counts take for blanking. */
static void
av_store(auravision_t *dev, auravision_line_t line, void *priv, int width, int lines, int blank_x, int blank_y)
{
    uint8_t in[AV_STORE_W * 2];

    if ((width <= 0) || (width > AV_STORE_W))
        return;

    const int left = av_count(dev, AV_CROP_LEFT);
    const int top  = av_count(dev, AV_CROP_TOP);
    /* Samples and lines kept of each 65536, 0 for all (the VxP524 takes the
       inverse, in 8.8 fixed point): the driver writes A6C0h to fit 638
       samples to 416. */
    const uint32_t scale_x = dev->regs[AV_SCALE_X] | (dev->regs[AV_SCALE_X + 1] << 8);
    const uint32_t scale_y = dev->regs[AV_SCALE_Y] | (dev->regs[AV_SCALE_Y + 1] << 8);
    const uint32_t step_x  = scale_x ? (0x1000000 / scale_x) : 0x100;
    const uint32_t step_y  = scale_y ? (0x1000000 / scale_y) : 0x100;
    const int      chroma  = (dev->regs[AV_INPUT_CFG_B] & AV_INPUT_422) ? ~1 : ~3;

    int w = av_count(dev, AV_CROP_RIGHT) - left;
    int h = av_count(dev, AV_CROP_BOTTOM) - top;

    if (scale_x)
        w = (int) ((w * (int64_t) scale_x) >> 16);
    if (scale_y)
        h = (int) ((h * (int64_t) scale_y) >> 16);
    w = ((w > AV_STORE_W) ? AV_STORE_W : w) & ~1;
    h = (h > AV_STORE_H) ? AV_STORE_H : h;
    if ((w <= 0) || (h <= 0))
        return;

    for (int y = 0; y < h; y++) {
        const int src   = top + (int) ((y * (uint64_t) step_y) >> 8) - blank_y;
        const int valid = (src >= 0) && (src < lines) && line(priv, src, in);
        uint8_t  *out   = dev->store[y];

        for (int x = 0; x < w; x += 2) {
            uint8_t luma[2] = { 16, 16 };
            uint8_t cb = 128, cr = 128;

            for (int i = 0; i < 2; i++) {
                const int sx = left + (int) (((x + i) * (uint64_t) step_x) >> 8) - blank_x;

                if (!valid || (sx < 0) || (sx >= width))
                    continue;
                luma[i] = in[sx * 2];
                if (i == 0) {
                    cb = in[(sx & chroma) * 2 + 1];
                    cr = in[(sx & chroma) * 2 + 3];
                }
            }
            out[x * 2]     = dev->luma[luma[0]];
            out[x * 2 + 1] = dev->chroma[cb];
            out[x * 2 + 2] = dev->luma[luma[1]];
            out[x * 2 + 3] = dev->chroma[cr];
        }
    }
    dev->store_w = w;
    dev->store_h = h;
}

void
auravision_field(auravision_t *dev, auravision_line_t line, void *priv, int width, int lines)
{
    if ((dev->regs[AV_INPUT_CFG_A] & (AV_INPUT_RESET | AV_INPUT_ENABLE)) == AV_INPUT_ENABLE)
        av_store(dev, line, priv, width, lines, AV_INPUT_LEFT, AV_INPUT_TOP);
}

static bool
av_host_line(void *priv, int line, uint8_t *yuyv)
{
    const auravision_t *dev = priv;

    memcpy(yuyv, &dev->host[(size_t) line * dev->host_w * 2], (size_t) dev->host_w * 2);
    return true;
}

/* A picture from the host, in the same order as one is read. It takes the
   decoder's place at the crop and the scaler, here once it is complete. */
void
auravision_write_data(auravision_t *dev, uint16_t val)
{
    if (!dev->write_pos) {
        const int w = av_count(dev, AV_SRC_WIDTH) + 1;
        const int h = av_count(dev, AV_SRC_HEIGHT) + 1;
        uint8_t  *p = realloc(dev->host, (size_t) w * h * 2);

        if (!p)
            return;
        dev->host   = p;
        dev->host_w = w;
        dev->host_h = h;
    }

    const uint32_t size = (uint32_t) dev->host_w * (uint32_t) dev->host_h;
    if (dev->write_pos >= size)
        return;
    dev->host[dev->write_pos * 2]     = val & 0xff;
    dev->host[dev->write_pos * 2 + 1] = val >> 8;
    if (++dev->write_pos == size)
        av_store(dev, av_host_line, dev, dev->host_w, dev->host_h, 0, 0);
}

/* --- Output -------------------------------------------------------------- */

static inline uint8_t
av_clip(int v)
{
    return (v < 0) ? 0 : ((v > 255) ? 255 : (uint8_t) v);
}

static inline int
av_mix(int a, int b, int frac) /* frac: 0-2047 */
{
    return a + (((b - a) * frac) >> 11);
}

/* One line of the store as RGB, between line y and the next by frac. */
static void
av_convert_line(const auravision_t *dev, int y, int frac, int w, uint32_t *rgb)
{
    const uint8_t *a = dev->store[y];
    const uint8_t *b = dev->store[(y + 1 < dev->store_h) ? (y + 1) : y];

    for (int x = 0; x < w; x++) {
        const int c  = (x & ~1) * 2;
        const int l  = (av_mix(a[x * 2], b[x * 2], frac) - 16) * 298 + 128;
        const int cb = av_mix(a[c + 1], b[c + 1], frac) - 128;
        const int cr = av_mix(a[c + 3], b[c + 3], frac) - 128;

        rgb[x] = ((uint32_t) av_clip((l + 409 * cr) >> 8) << 16) |
                 ((uint32_t) av_clip((l - 100 * cb - 208 * cr) >> 8) << 8) |
                 av_clip((l + 516 * cb) >> 8);
    }
}

/* Whether the display shows the key colour at a pixel. Its card compares the
   analog signals, telling only whether each of them is on. */
static inline bool
av_keyed(const auravision_t *dev, uint32_t pixel)
{
    if (dev->key >= AURAVISION_KEY_ALWAYS)
        return true;

    const int color = (((pixel & 0xff0000) > 0x800000) << 2) | (((pixel & 0xff00) > 0x8000) << 1) |
                      ((pixel & 0xff) > 0x80);

    return color == dev->key;
}

/* The display's dot at a count of the chip, from the active display's first. */
static int
av_dot(const auravision_t *dev, int count, int back_porch)
{
    const int total = dev->monitor ? dev->monitor->mon_total_dots : 0;

    count = count * av_dots_per_clock(dev) + AV_OUTPUT_DELAY;
    if ((total > 0) && (dev->dots > 0)) {
        const int round = (count >= 0) ? (dev->dots / 2) : -(dev->dots / 2);
        count = (count * total + round) / dev->dots;
    }
    return count - back_porch;
}

void
auravision_mix(auravision_t *dev, bitmap_t *target, int x, int y, int w, int h,
               int back_porch_x, int back_porch_y)
{
    uint32_t  rgb[AV_STORE_W + 1];
    const int origin_y  = y - back_porch_y;
    const int left_clk  = av_x_edge(dev, AV_WIN_LEFT, AV_WIN_X_HIGH, 5);
    const int right_clk = av_x_edge(dev, AV_WIN_RIGHT, AV_WIN_X_HIGH, 0);
    const int left      = x + av_dot(dev, left_clk, back_porch_x);
    const int top       = origin_y + av_y_edge(dev, AV_WIN_TOP, AV_WIN_Y_HIGH, 6);
    int       right     = x + av_dot(dev, right_clk + 1, back_porch_x);
    int       bottom    = origin_y + av_y_edge(dev, AV_WIN_BOTTOM, AV_WIN_Y_HIGH, 0) + 1;
    int       vp_left   = left;
    int       vp_top    = top;

    if (dev->vp_origin_valid) {
        int       orig_x_clk = av_x_edge(dev, AV_VP_ORIGIN_X, AV_VP_ORIGIN_H, 0);
        const int hcount     = av_hcount(dev);

        /* The driver wraps a negative origin by adding the line's count. */
        if ((orig_x_clk > right_clk) && (hcount > 0))
            orig_x_clk -= hcount;
        vp_left = x + av_dot(dev, orig_x_clk, back_porch_x);
        vp_top  = origin_y + av_y_edge(dev, AV_VP_ORIGIN_Y, AV_VP_ORIGIN_H, 6);
    }

    dev->saved_w = dev->saved_h = 0;
    if ((dev->regs[AV_OUT_CTRL_B] & (AV_OUTB_ENABLE | AV_OUTB_RESET)) != AV_OUTB_ENABLE)
        return;
    if ((dev->key < 0) || !(dev->regs[AV_DISP_CTRL] & AV_DISP_WINDOW) || !dev->store_w)
        return;

    const int x0 = (left > x) ? left : x;
    const int y0 = (top > y) ? top : y;
    if (right > x + w)
        right = x + w;
    if (bottom > y + h)
        bottom = y + h;
    if (right > target->w)
        right = target->w;
    if (bottom > target->h)
        bottom = target->h;
    if ((x0 < 0) || (y0 < 0) || (x0 >= right) || (y0 >= bottom))
        return;

    const size_t need = (size_t) (right - x0) * (bottom - y0);
    if (need > dev->saved_size) {
        uint32_t *grown = realloc(dev->saved, need * sizeof(uint32_t));
        if (!grown)
            return;
        dev->saved      = grown;
        dev->saved_size = need;
    }
    dev->saved_x = x0;
    dev->saved_y = y0;
    dev->saved_w = right - x0;
    dev->saved_h = bottom - y0;

    /* 2048 for one display dot per sample of the viewport */
    const uint8_t out_a  = dev->regs[AV_OUT_CTRL_A];
    const uint8_t out_b  = dev->regs[AV_OUT_CTRL_B];
    int           step_x = (out_a & AV_OUTA_ZOOM_X) ? av_zoom(dev, AV_ZOOM_X) : 2048;
    const int     step_y = (out_b & AV_OUTB_ZOOM_Y) ? av_zoom(dev, AV_ZOOM_Y) : 2048;
    /* in 32-bit units: 2 samples of 4:2:2, or 2 2/3 of 4:1:1 */
    int           vp_w   = (dev->regs[AV_VP_WIDTH] | ((dev->regs[AV_VP_HIGH] & 0x10) << 4)) + 1;
    int           vp_h   = (dev->regs[AV_VP_HEIGHT] | ((dev->regs[AV_VP_HIGH] & 0x03) << 8)) + 1;
    int           shown  = -1;

    vp_w = (dev->regs[AV_INPUT_CFG_B] & AV_INPUT_422) ? (vp_w * 2) : ((vp_w * 8) / 3);
    step_x /= av_dots_per_clock(dev);
    if (dev->monitor && (dev->monitor->mon_total_dots > 0) && (dev->dots > 0))
        step_x = (step_x * dev->dots) / dev->monitor->mon_total_dots;
    if (vp_w > dev->store_w)
        vp_w = dev->store_w;
    if (vp_h > dev->store_h)
        vp_h = dev->store_h;

    for (int row = y0; row < bottom; row++) {
        uint32_t *p    = &target->line[row][x0];
        int       v    = (row - vp_top) * step_y;
        int       line;

        if (v < 0)
            v = 0;
        line = v >> 11;

        memcpy(&dev->saved[(size_t) (row - y0) * dev->saved_w], p, dev->saved_w * sizeof(uint32_t));
        if (line >= vp_h) {
            line = vp_h - 1;
            v    = line << 11;
        }
        v = (out_b & AV_OUTB_SMOOTH_Y) ? v : (v & ~2047);
        if (v != shown) {
            av_convert_line(dev, line, v & 2047, vp_w, rgb);
            rgb[vp_w] = rgb[vp_w - 1];
            shown     = v;
        }

        int u = (x0 - vp_left) * step_x;
        for (int col = 0; col < dev->saved_w; col++, u += step_x) {
            if (!av_keyed(dev, p[col]))
                continue;

            const int cu = (u < 0) ? 0 : u;
            const int sx = ((cu >> 11) < vp_w) ? (cu >> 11) : (vp_w - 1);
            if ((out_a & AV_OUTA_SMOOTH_X) && (cu & 2047)) {
                const uint32_t a    = rgb[sx];
                const uint32_t b    = rgb[sx + 1];
                const int      frac = cu & 2047;

                p[col] = ((uint32_t) av_mix((a >> 16) & 0xff, (b >> 16) & 0xff, frac) << 16) |
                         ((uint32_t) av_mix((a >> 8) & 0xff, (b >> 8) & 0xff, frac) << 8) |
                         (uint32_t) av_mix(a & 0xff, b & 0xff, frac);
            } else
                p[col] = rgb[sx];
        }
    }
}

void
auravision_restore(auravision_t *dev, bitmap_t *target)
{
    for (int row = 0; row < dev->saved_h; row++)
        memcpy(&target->line[dev->saved_y + row][dev->saved_x],
               &dev->saved[(size_t) row * dev->saved_w], dev->saved_w * sizeof(uint32_t));
    dev->saved_w = dev->saved_h = 0;
}

static void
av_mixer_mix(bitmap_t *target, int x, int y, int w, int h, void *priv)
{
    auravision_t *dev = priv;

    if (!dopause)
        av_vsync(dev);
    auravision_mix(dev, target, x, y, w, h, dev->monitor->mon_back_porch_x, dev->monitor->mon_back_porch_y);
}

static void
av_mixer_restore(bitmap_t *target, void *priv)
{
    auravision_restore(priv, target);
}

static const video_mixer_t av_mixer = { .mix = av_mixer_mix, .restore = av_mixer_restore };

void
auravision_set_monitor(auravision_t *dev, monitor_t *monitor)
{
    if (dev->monitor)
        video_set_mixer_monitor(dev->monitor, NULL, NULL);
    dev->monitor = monitor;
    if (monitor)
        video_set_mixer_monitor(monitor, &av_mixer, dev);
}

/* --- Device -------------------------------------------------------------- */

void *
auravision_i2c_bus(auravision_t *dev)
{
    return i2c_gpio_get_bus(dev->i2c);
}

void
auravision_reset(auravision_t *dev)
{
    memset(dev->regs, 0, sizeof(dev->regs));
    dev->regs[AV_I2C]         = AV_I2C_SCL | AV_I2C_SDA;
    dev->regs[AV_OUT_CTRL_B]  = AV_OUTB_RESET;
    dev->regs[AV_INPUT_CFG_A] = AV_INPUT_RESET;
    for (int i = 0; i < 256; i++)
        dev->luma[i] = dev->chroma[i] = (uint8_t) i;
    i2c_gpio_set(dev->i2c, 1, 1);
    dev->store_w = dev->store_h = 0;
    dev->read_pos = dev->write_pos = 0;
    dev->key             = -1;
    dev->field_parity    = 0;
    dev->vp_origin_valid = false;
    av_update_irq(dev);
}

auravision_t *
auravision_init(void)
{
    auravision_t *dev = calloc(1, sizeof(auravision_t));

    dev->i2c = i2c_gpio_init("auravision_i2c");
    auravision_reset(dev);
    return dev;
}

void
auravision_close(auravision_t *dev)
{
    auravision_set_monitor(dev, NULL);
    i2c_gpio_close(dev->i2c);
    free(dev->saved);
    free(dev->host);
    free(dev);
}
