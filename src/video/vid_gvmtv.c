/*
 * 86Box    A hypervisor and IBM PC system emulator that specializes in
 *          running old operating systems and software designed for IBM
 *          PC systems and compatibles from 1981 through fairly recent
 *          system designs based on the PCI bus.
 *
 *          This file is part of the 86Box distribution.
 *
 *          I-O DATA GV-MTV/98 TV tuner, overlay and capture card (C-bus).
 *
 *          The PC's analog RGB loops through the card, which shows TV wherever
 *          it finds the key colour in the TV window. No documentation of the
 *          board is public, and no board was at hand: its registers follow
 *          what I-O DATA's Windows 95 driver writes and accepts, and in part
 *          a disassembly of that driver.
 */
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <wchar.h>
#define HAVE_STDARG_H
#include <86box/86box.h>
#include <86box/device.h>
#include <86box/i2c.h>
#include <86box/io.h>
#include <86box/mem.h>
#include <86box/pic.h>
#include <86box/sound.h>
#include <86box/timer.h>
#include <86box/plat_unused.h>
#include <86box/video.h>
#include <86box/vid_auravision.h>
#include <86box/vid_capture.h>
#include <86box/vid_philips_tuner.h>
#include <86box/vid_saa7110.h>
#include <86box/vid_video_input.h>

/* Board registers, 16 bits wide, indexed from 4000h */
#define GVMTV_CTRL       0      /* 4000h */
#define GVMTV_SYNC       1      /* 4002h: selects a sync time to read */
#define GVMTV_PLL        2      /* 4004h: display dots per line / 4 - 1 */
#define GVMTV_PLL_CTRL   3      /* 4006h */
#define GVMTV_PLL_HALF   0x0002 /* 4006h: half the clock; the driver writes 2*pll+1 to 4004h */
#define GVMTV_VSYNC      0x0008 /* 4000h read: vertical retrace */
#define GVMTV_BOARD_98   0x0010 /* 4000h read bits 8:4 = 10h: BoardType 3 (GV-MTV/98, C-bus) */
#define GVMTV_OVERLAY    0x0002 /* 4000h write: the picture replaces the key colour */
#define GVMTV_KEY_SHIFT  2      /* 4000h write bits 4:2: the key colour, bit 3 green */
#define GVMTV_WINKEY     0x0020 /* 4000h write: show picture over whole window (no colour key); UNTESTED */
#define GVMTV_IRQ_EN     0x1000 /* 4000h write bit 12: enable board IRQ routing; UNTESTED */

/* The decoder's input selection, 20h: the driver's settings. */
#define GVMTV_INPUT      0x20
#define GVMTV_INPUT_TV   0xb8 /* video 1 is D8h, video 2 BAh, S-video 59h */

#define GVMTV_DATA        0x7fff /* index of a picture, read or written */
#define GVMTV_SYNC_CLOCK  22000000.0

#define GVMTV_CHUNK      256

typedef struct gvmtv_t {
    uint16_t base;
    uint8_t  irq;
    bool     av_irq;
    bool     irq_raised;
    uint16_t index;
    uint16_t board[4];
    uint16_t mem_latch;
    bool     mem_latch_valid;

    auravision_t               *av;
    philips_tuner_t            *tuner;
    saa7110_t                   decoder;
    video_input_field_t         input;
    video_input_audio_reader_t  audio;
    int                         width;
    pc_timer_t                  field_timer;

    uint8_t sound[16];
    uint8_t sound_addr;
    bool    sound_pending;
    void   *speakers; /* NULL when cabled to the line in */
    mem_mapping_t               mem;
} gvmtv_t;

#ifdef ENABLE_GVMTV_LOG
int gvmtv_do_log = ENABLE_GVMTV_LOG;

static void
gvmtv_log(const char *fmt, ...)
{
    va_list ap;

    if (gvmtv_do_log) {
        va_start(ap, fmt);
        pclog_ex(fmt, ap);
        va_end(ap);
    }
}
#else
#    define gvmtv_log(fmt, ...)
#endif

/* Sony CXA audio/MTS processor at I2C 80h: regs 0-3 SVF/CF/CV/SEP, regs 4-5
   right/left volume in bits 7:3 (0..31), regs 6-7 bass/treble/mute (7 bit 0 =
   unmute). Reading 81h reports stereo (bit 6 = 0) / bilingual (bits 6:5 = 10)
   / mono (bits 6:5 = 11). Only the volume and the mute do anything here. */
static uint8_t
gvmtv_sound_start(UNUSED(void *bus), UNUSED(uint8_t addr), uint8_t read, void *priv)
{
    gvmtv_t *dev = priv;

    dev->sound_pending = !read;
    return 1;
}

static uint8_t
gvmtv_sound_read(UNUSED(void *bus), UNUSED(uint8_t addr), UNUSED(void *priv))
{
    gvmtv_log("GV-MTV: I2C 81 read\n");
    return 0x20; /* HACK: always stereo, whatever the station sends */
}

static uint8_t
gvmtv_sound_write(UNUSED(void *bus), UNUSED(uint8_t addr), uint8_t data, void *priv)
{
    gvmtv_t *dev = priv;

    if (dev->sound_pending)
        dev->sound_addr = data & 0x0f;
    else {
        dev->sound[dev->sound_addr] = data;
        dev->sound_addr             = (dev->sound_addr + 1) & 0x0f;
    }
    dev->sound_pending = false;
    return 1;
}

/* --- Display sync -------------------------------------------------------- */

/* How long the sync signal selected at 4002h stays at one level: 0 and 1 for
   the horizontal sync, counted at 22 MHz, and 2 and 3 for the vertical,
   counted in lines. The driver's refresh rate is 22000000 / (0 + 1) / (2 + 3),
   and it takes the display for interlaced if 2 + 3 is less than its height.
   GUESS: which level is which is not known, here the pulse comes second. */
static uint16_t
gvmtv_sync_time(const gvmtv_t *dev)
{
    const uint64_t frame = auravision_frame_us(dev->av);
    const int      lines = video_primary_monitor->mon_total_lines;
    const int      sel   = dev->board[GVMTV_SYNC] & 3;

    gvmtv_log("GV-MTV: display %u us, %d lines, %d dots, sync %d x %d, back porch %d x %d\n", (unsigned) frame, lines,
              video_primary_monitor->mon_total_dots, video_primary_monitor->mon_sync_x, video_primary_monitor->mon_sync_y,
              video_primary_monitor->mon_back_porch_x, video_primary_monitor->mon_back_porch_y);
    if (!frame || (lines <= 0))
        return 0; /* no signal: "The RGB cable is not connected" */

    const monitor_t *mon    = video_primary_monitor;
    const double     period = (sel & 2) ? (double) lines
                                        : ((GVMTV_SYNC_CLOCK * (double) frame) / 1000000.0 / lines);
    const double     part   = (sel & 2) ? ((double) mon->mon_sync_y / lines)
                                        : ((double) mon->mon_sync_x / ((mon->mon_total_dots > 0) ? mon->mon_total_dots : 1));
    uint32_t         pulse  = (uint32_t) (period * ((sel & 1) ? part : (1.0 - part)) + 0.5);

    if (!pulse)
        pulse = 1;
    return (pulse > 0x03ff) ? 0x03ff : (uint16_t) pulse;
}

static void
gvmtv_update_irq(gvmtv_t *dev)
{
    const bool want = dev->av_irq && !!(dev->board[GVMTV_CTRL] & GVMTV_IRQ_EN);

    if (want != dev->irq_raised) {
        dev->irq_raised = want;
        if (want)
            picint(1 << dev->irq);
        else
            picintc(1 << dev->irq);
    }
}

static void
gvmtv_irq_cb(void *priv, bool active)
{
    gvmtv_t *dev = priv;

    dev->av_irq = active;
    gvmtv_update_irq(dev);
}

/* --- Ports --------------------------------------------------------------- */

static void
gvmtv_outb(uint16_t port, uint8_t val, void *priv)
{
    gvmtv_t *dev = priv;

    if (!(port & 3)) {
        dev->index = val;
        return;
    }
    if ((port & 3) != 2) {
        gvmtv_log("GV-MTV: OUTB +%u = %02X\n", port & 3, val);
        return;
    }
    if (dev->index > 0xff) {
        gvmtv_log("GV-MTV: W8 %04X = %02X\n", dev->index, val);
        return;
    }
    if ((dev->index != 0x34) && ((dev->index < 0x5d) || (dev->index > 0x5f)))
        gvmtv_log("GV-MTV: W %02X = %02X\n", dev->index, val);
    auravision_write(dev->av, (uint8_t) dev->index, val);
}

static void
gvmtv_outw(uint16_t port, uint16_t val, void *priv)
{
    gvmtv_t *dev = priv;

    if (!(port & 3)) {
        dev->index = val;
        return;
    }
    if (((port & 3) == 2) && (dev->index == GVMTV_DATA)) {
        auravision_write_data(dev->av, val);
        return;
    }
    if (((port & 3) != 2) || ((dev->index & 0xfff9) != 0x4000)) {
        gvmtv_log("GV-MTV: W16 +%u %04X = %04X\n", port & 3, dev->index, val);
        return;
    }
    gvmtv_log("GV-MTV: [%04X] = %04X\n", dev->index, val);
    dev->board[(dev->index >> 1) & 3] = val;
    const int pll = dev->board[GVMTV_PLL];
    auravision_set_dots(dev->av, pll ? ((pll + 1) * ((dev->board[GVMTV_PLL_CTRL] & GVMTV_PLL_HALF) ? 2 : 4)) : 0);
    if (dev->board[GVMTV_CTRL] & GVMTV_WINKEY)
        auravision_set_key(dev->av, AURAVISION_KEY_ALWAYS);
    else if (dev->board[GVMTV_CTRL] & GVMTV_OVERLAY)
        auravision_set_key(dev->av, (dev->board[GVMTV_CTRL] >> GVMTV_KEY_SHIFT) & 7);
    else
        auravision_set_key(dev->av, -1);
    gvmtv_update_irq(dev);
}

static uint8_t
gvmtv_inb(uint16_t port, void *priv)
{
    gvmtv_t *dev = priv;

    if (!(port & 3))
        return (uint8_t) dev->index;
    if (((port & 3) != 2) || (dev->index > 0xff)) {
        gvmtv_log("GV-MTV: R8 +%u %04X\n", port & 3, dev->index);
        return 0xff;
    }

    uint8_t ret = auravision_read(dev->av, (uint8_t) dev->index);
    if (dev->index == 0x10)
        ret = (uint8_t) (dev->base >> 2); /* the address switches */
    if ((dev->index != 0x34) && (dev->index != 0xd3)) /* polled */
        gvmtv_log("GV-MTV: R %02X -> %02X\n", dev->index, ret);
    return ret;
}

static uint16_t
gvmtv_inw(uint16_t port, void *priv)
{
    gvmtv_t *dev = priv;
    uint16_t ret = 0xffff;

    if (!(port & 3))
        return dev->index;
    if (((port & 3) == 2) && (dev->index == GVMTV_DATA))
        return auravision_read_data(dev->av);
    if (((port & 3) != 2) || ((dev->index & 0xfff9) != 0x4000)) {
        gvmtv_log("GV-MTV: R16 +%u %04X\n", port & 3, dev->index);
        return ret;
    }

    const int reg = (dev->index >> 1) & 3;
    if (reg == GVMTV_CTRL) /* polled */
        return GVMTV_BOARD_98 | (auravision_in_vsync(dev->av) ? GVMTV_VSYNC : 0);
    if (reg == GVMTV_SYNC)
        ret = gvmtv_sync_time(dev);
    else
        ret = dev->board[reg];
    gvmtv_log("GV-MTV: [%04X] -> %04X\n", dev->index, ret);
    return ret;
}

/* UNTESTED: the memory window and the interrupt come from a disassembly of the
   driver; nothing run so far has used either. The window ignores the address
   and hands out the picture in order, as the data port does. */
static uint16_t
gvmtv_mem_readw(UNUSED(uint32_t addr), void *priv)
{
    gvmtv_t *dev = priv;

    if (auravision_mem_enabled(dev->av))
        return auravision_read_data(dev->av);
    return 0xffff;
}

static void
gvmtv_mem_writew(UNUSED(uint32_t addr), uint16_t val, void *priv)
{
    gvmtv_t *dev = priv;

    if (auravision_mem_enabled(dev->av))
        auravision_write_data(dev->av, val);
}

static uint8_t
gvmtv_mem_read(uint32_t addr, void *priv)
{
    gvmtv_t *dev = priv;

    if (!auravision_mem_enabled(dev->av))
        return 0xff;
    if (!(addr & 1)) {
        dev->mem_latch       = auravision_read_data(dev->av);
        dev->mem_latch_valid = true;
        return (uint8_t) (dev->mem_latch & 0xff);
    }
    if (dev->mem_latch_valid) {
        dev->mem_latch_valid = false;
        return (uint8_t) (dev->mem_latch >> 8);
    }
    return (uint8_t) (auravision_read_data(dev->av) >> 8);
}

static void
gvmtv_mem_write(uint32_t addr, uint8_t val, void *priv)
{
    gvmtv_t *dev = priv;

    if (!auravision_mem_enabled(dev->av))
        return;
    if (!(addr & 1)) {
        dev->mem_latch = val;
    } else {
        auravision_write_data(dev->av, (uint16_t) (dev->mem_latch | ((uint16_t) val << 8)));
    }
}

/* --- Video and sound ----------------------------------------------------- */

static bool
gvmtv_line(void *priv, int line, uint8_t *yuyv)
{
    gvmtv_t *dev = priv;

    saa7110_render_line(&dev->decoder, &dev->input, line, (unsigned) dev->width, true, yuyv);
    return true;
}

static void
gvmtv_field_timer(void *priv)
{
    gvmtv_t   *dev  = priv;
    const bool pal  = video_input_is_50hz();
    const bool rf   = dev->decoder.regs[GVMTV_INPUT] == GVMTV_INPUT_TV;
    bool       emit = philips_tuner_select(dev->tuner, rf);

    timer_on_auto(&dev->field_timer, video_input_field_period(pal));
    emit = video_input_field_next(&dev->input) && emit;
    if (saa7110_field(&dev->decoder, emit, pal, &dev->width) && dev->width)
        auravision_field(dev->av, gvmtv_line, dev, dev->width, pal ? 288 : 240);
    else if (rf && !emit && saa7110_snow_field(&dev->decoder, pal, &dev->width) && dev->width)
        auravision_field(dev->av, gvmtv_line, dev, dev->width, pal ? 288 : 240);
    auravision_field_end(dev->av);
}

/* The TV sound, added to buffer from lead_us on.
   HACK: the square of the volume setting stands in for the chip's real volume
   law, which is not known. */
static void
gvmtv_sound(gvmtv_t *dev, int32_t *buffer, int frames, int rate, int64_t lead_us)
{
    int16_t in[GVMTV_CHUNK * 2];

    if ((frames <= 0) || (rate <= 0))
        return;

    const int on      = dev->sound[7] & 1;
    const int vol_l   = dev->sound[5] >> 3;
    const int vol_r   = dev->sound[4] >> 3;
    const int gain[2] = { on * vol_l * vol_l, on * vol_r * vol_r };

    for (int done = 0; done < frames;) {
        const int     n    = ((frames - done) > GVMTV_CHUNK) ? GVMTV_CHUNK : (frames - done);
        const int64_t lead = lead_us + ((int64_t) done * 1000000) / rate;

        if (!video_input_consumer_audio_read(dev->input.consumer, &dev->audio, in, (size_t) n, (uint32_t) rate, lead))
            return;
        for (int i = 0; i < n * 2; i++)
            buffer[done * 2 + i] += (int32_t) (((int64_t) in[i] * gain[i & 1]) >> 10);
        done += n;
    }
}

/* The audio out, into the sound card's line in */
static void
gvmtv_line_out(int16_t *buffer, int frames, int rate, void *priv)
{
    int32_t out[GVMTV_CHUNK * 2];

    for (int done = 0; (rate > 0) && (done < frames);) {
        const int n = ((frames - done) > GVMTV_CHUNK) ? GVMTV_CHUNK : (frames - done);

        for (int i = 0; i < n * 2; i++)
            out[i] = buffer[done * 2 + i];
        gvmtv_sound(priv, out, n, rate, sound_in_line_lead_us() + ((int64_t) done * 1000000) / rate);
        for (int i = 0; i < n * 2; i++)
            buffer[done * 2 + i] = (int16_t) ((out[i] > 32767) ? 32767 : ((out[i] < -32768) ? -32768 : out[i]));
        done += n;
    }
}

/* or straight to speakers: the block ends now. */
static void
gvmtv_speakers(int32_t *buffer, const uint16_t len, void *priv)
{
    gvmtv_t  *dev  = priv;
    const int rate = sound_source_get_rate(dev->speakers);

    if (rate > 0)
        gvmtv_sound(dev, buffer, len, rate, -((int64_t) len * 1000000) / rate);
}

/* --- Device -------------------------------------------------------------- */

static void
gvmtv_reset(void *priv)
{
    gvmtv_t *dev = priv;

    dev->index           = 0;
    dev->av_irq          = false;
    dev->mem_latch       = 0;
    dev->mem_latch_valid = false;
    memset(dev->board, 0, sizeof(dev->board));
    memset(dev->sound, 0, sizeof(dev->sound));
    gvmtv_update_irq(dev);
    auravision_reset(dev->av);
    auravision_set_dots(dev->av, 0);
    saa7110_reset(&dev->decoder);
    philips_tuner_reset(dev->tuner);
}

static void *
gvmtv_init(UNUSED(const device_t *info))
{
    gvmtv_t *dev = calloc(1, sizeof(gvmtv_t));

    dev->base          = (uint16_t) device_get_config_hex16("base");
    dev->irq           = (uint8_t) device_get_config_int("irq");
    const uint32_t mem = (uint32_t) device_get_config_hex20("mem_addr");

    dev->av             = auravision_init();
    auravision_set_irq(dev->av, gvmtv_irq_cb, dev);
    void *bus           = auravision_i2c_bus(dev->av);
    dev->input.consumer = video_input_consumer_attach(NULL, NULL);
    dev->tuner          = philips_tuner_init(bus, 0xc2 >> 1, PHILIPS_TUNER_ALPS_JAPAN, dev->input.consumer, false);
    saa7110_init(&dev->decoder);
    saa7110_i2c_attach(bus, 0x9c >> 1, &dev->decoder);
    i2c_sethandler(bus, 0x80 >> 1, 1, gvmtv_sound_start, gvmtv_sound_read, gvmtv_sound_write, NULL, dev);

    io_sethandler(dev->base, 4, gvmtv_inb, gvmtv_inw, NULL, gvmtv_outb, gvmtv_outw, NULL, dev);
    if (mem)
        mem_mapping_add(&dev->mem, mem, 0x8000, gvmtv_mem_read, gvmtv_mem_readw, NULL,
                        gvmtv_mem_write, gvmtv_mem_writew, NULL, NULL, MEM_MAPPING_EXTERNAL, dev);

    gvmtv_reset(dev);
    auravision_set_monitor(dev->av, video_primary_monitor);
    timer_add(&dev->field_timer, gvmtv_field_timer, dev, 0);
    timer_on_auto(&dev->field_timer, video_input_field_period(video_input_is_50hz()));
    if (device_get_config_int("audio_out"))
        sound_in_add_source(gvmtv_line_out, dev);
    else {
        dev->speakers = sound_source_add_stream(I_NORMAL, gvmtv_speakers, dev);
        if (dev->speakers)
            sound_source_set_label(dev->speakers, "TV");
    }
    gvmtv_log("GV-MTV: base %04X irq %u mem %05X\n", dev->base, dev->irq, mem);
    return dev;
}

static void
gvmtv_close(void *priv)
{
    gvmtv_t *dev = priv;

    if (dev->irq_raised)
        picintc(1 << dev->irq);
    if (dev->speakers)
        sound_source_remove(dev->speakers);
    else
        sound_in_remove_source(gvmtv_line_out, dev);
    timer_disable(&dev->field_timer);
    philips_tuner_close(dev->tuner);
    auravision_close(dev->av);
    video_input_consumer_detach(dev->input.consumer);
    free(dev);
}

static const device_config_t gvmtv_config[] = {
    // clang-format off
    {
        .name           = "base",
        .description    = "Address",
        .type           = CONFIG_HEX16,
        .default_string = NULL,
        .default_int    = 0x05d0,
        .file_filter    = NULL,
        .spinner        = { 0 },
        .selection      = {
            { .description = "04D0h", .value = 0x04d0 },
            { .description = "04D4h", .value = 0x04d4 },
            { .description = "04D8h", .value = 0x04d8 },
            { .description = "04DCh", .value = 0x04dc },
            { .description = "05D0h", .value = 0x05d0 },
            { .description = "05D4h", .value = 0x05d4 },
            { .description = "05D8h", .value = 0x05d8 },
            { .description = "05DCh", .value = 0x05dc },
            { .description = "06D0h", .value = 0x06d0 },
            { .description = "06D4h", .value = 0x06d4 },
            { .description = "06D8h", .value = 0x06d8 },
            { .description = "06DCh", .value = 0x06dc },
            { .description = "07D0h", .value = 0x07d0 },
            { .description = "07D4h", .value = 0x07d4 },
            { .description = "07D8h", .value = 0x07d8 },
            { .description = "07DCh", .value = 0x07dc },
            { .description = ""                       }
        },
        .bios           = { { 0 } }
    },
    {
        .name           = "irq",
        .description    = "IRQ",
        .type           = CONFIG_SELECTION,
        .default_string = NULL,
        .default_int    = 10,
        .file_filter    = NULL,
        .spinner        = { 0 },
        .selection      = {
            { .description = "INT0 (IRQ 3)",   .value = 3  },
            { .description = "INT1 (IRQ 5)",   .value = 5  },
            { .description = "INT2 (IRQ 6)",   .value = 6  },
            { .description = "INT41 (IRQ 10)", .value = 10 },
            { .description = ""                            }
        },
        .bios           = { { 0 } }
    },
    {
        .name           = "mem_addr",
        .description    = "Memory address",
        .type           = CONFIG_HEX20,
        .default_string = NULL,
        .default_int    = 0,
        .file_filter    = NULL,
        .spinner        = { 0 },
        .selection      = {
            { .description = "Disabled", .value = 0       },
            { .description = "C8000h",   .value = 0xc8000 },
            { .description = "D0000h",   .value = 0xd0000 },
            { .description = ""                           }
        },
        .bios           = { { 0 } }
    },
    {
        .name           = "audio_out",
        .description    = "Audio output",
        .type           = CONFIG_SELECTION,
        .default_string = NULL,
        .default_int    = 0,
        .file_filter    = NULL,
        .spinner        = { 0 },
        .selection      = {
            { .description = "Speakers",             .value = 0 },
            { .description = "Sound card (line in)", .value = 1 },
            { .description = ""                                 }
        },
        .bios           = { { 0 } }
    },
    { .name = "", .description = "", .type = CONFIG_END }
    // clang-format on
};

const device_t gvmtv98_device = {
    .name          = "I-O DATA GV-MTV/98",
    .internal_name = "gvmtv98",
    .flags         = DEVICE_CBUS | DEVICE_VIDEO_IN,
    .local         = 0,
    .init          = gvmtv_init,
    .close         = gvmtv_close,
    .reset         = gvmtv_reset,
    .available     = NULL,
    .speed_changed = NULL,
    .force_redraw  = NULL,
    .config        = gvmtv_config
};
