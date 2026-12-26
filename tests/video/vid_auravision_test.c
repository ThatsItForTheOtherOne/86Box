/* SPDX-License-Identifier: GPL-2.0-or-later
 * AuraVision video processor: registers, I2C pins, input crop and scale, and
 * the overlay with its key colour, zoom and restore.
 */
#undef NDEBUG
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <86box/86box.h>
#include <86box/i2c.h>
#include <86box/video.h>
#include <86box/vid_auravision.h>
#include <86box/vid_video_input.h>

#define MAGENTA 0xff00ffu
#define DESK    0x123456u
#define PORCH_X 48
#define PORCH_Y 33

/* ---- Stubs ---- */
int             dopause = 0;
static uint64_t now_us  = 1000000;

void     pclog_ex(const char *fmt, va_list ap) { (void) fmt; (void) ap; }
void     pclog(const char *fmt, ...) { (void) fmt; }
void     fatal(const char *fmt, ...) { (void) fmt; abort(); }
uint64_t video_input_get_emu_time_us(void) { return now_us; }

static const video_mixer_t *mixer;
static void                *mixer_priv;

void
video_set_mixer_monitor(monitor_t *monitor, const video_mixer_t *m, void *priv)
{
    (void) monitor;
    mixer      = m;
    mixer_priv = priv;
}

/* ---- Helpers ---- */
static bitmap_t screen;

static void
screen_fill(uint32_t color)
{
    for (int i = 0; i < screen.w * screen.h; i++)
        screen.dat[i] = color;
}

static void
write16(auravision_t *dev, uint8_t reg, int val)
{
    auravision_write(dev, reg, val & 0xff);
    auravision_write(dev, reg + 1, (val >> 8) & 0xff);
}

/* Luma is the sample number / 4 + the line, no colour. */
static bool
ramp_line(void *priv, int line, uint8_t *yuyv)
{
    (void) priv;
    for (int x = 0; x < 640; x++) {
        yuyv[x * 2]     = (uint8_t) (16 + x / 4 + line / 8);
        yuyv[x * 2 + 1] = 128;
    }
    return true;
}

/* The left half white, the right half red. */
static bool
halves_line(void *priv, int line, uint8_t *yuyv)
{
    (void) priv;
    (void) line;
    for (int x = 0; x < 640; x += 2) {
        const bool red = x >= 320;

        yuyv[x * 2]     = yuyv[x * 2 + 2] = red ? 81 : 235;
        yuyv[x * 2 + 1] = red ? 90 : 128;
        yuyv[x * 2 + 3] = red ? 240 : 128;
    }
    return true;
}

/* A window at x, y on a 640 x 480 screen, the way the driver programs it
   (inclusive right and bottom edges, 95h = 20h for /1 clock). */
static void
window(auravision_t *dev, int x, int y, int w, int h, int zoom_x, int zoom_y)
{
    const int left   = x + PORCH_X - 11;
    const int right  = left + w - 1;
    const int top    = y + PORCH_Y;
    const int bottom = top + h - 1;

    auravision_write(dev, 0xb0, left & 0xff);
    auravision_write(dev, 0xb4, right & 0xff);
    auravision_write(dev, 0xb5, (((left >> 8) & 7) << 5) | ((right >> 8) & 7));
    auravision_write(dev, 0xb8, top & 0xff);
    auravision_write(dev, 0xbc, bottom & 0xff);
    auravision_write(dev, 0xbd, (((top >> 8) & 3) << 6) | ((bottom >> 8) & 3));
    write16(dev, 0xc4, zoom_x);
    write16(dev, 0xc0, zoom_y);
    auravision_write(dev, 0x96, zoom_x ? 0x02 : 0x00);
    auravision_write(dev, 0x97, 0xa0 | (zoom_y ? 0x01 : 0x00));
    auravision_write(dev, 0x94, 0x00);
    auravision_write(dev, 0x95, 0x20);
    auravision_write(dev, 0x98, 0x00);
    auravision_write(dev, 0x92, 0xc4);
    auravision_set_key(dev, 5); /* magenta */
}

static void
input(auravision_t *dev, int scale_x, int scale_y, int vp_w, int vp_h)
{
    auravision_write(dev, 0x39, 0x1c);
    write16(dev, 0x40, 48);
    write16(dev, 0x44, 688);
    write16(dev, 0x48, 12);
    write16(dev, 0x4c, 252);
    write16(dev, 0x54, scale_x);
    write16(dev, 0x5b, scale_y);
    auravision_write(dev, 0x38, 0x0a);
    auravision_write(dev, 0xa4, (vp_w / 2 - 1) & 0xff);
    auravision_write(dev, 0xa6, (vp_h - 1) & 0xff);
    auravision_write(dev, 0xa7, (((vp_w / 2 - 1) >> 4) & 0x10) | (((vp_h - 1) >> 8) & 3));
}

/* ---- Tests ---- */
static bool test_irq_state;

static void
irq_cb(void *priv, bool active)
{
    (void) priv;
    test_irq_state = active;
}

static void
test_registers(auravision_t *dev)
{
    auravision_reset(dev);
    auravision_write(dev, 0x40, 0x31);
    assert(auravision_read(dev, 0x40) == 0x31);

    auravision_write(dev, 0x5d, 0x80);
    auravision_write(dev, 0x5e, 0x50);
    auravision_write(dev, 0x5f, 0x7f);
    auravision_write(dev, 0x5d, 0x81);
    assert(auravision_read(dev, 0x5e) == 0x81);
    auravision_write(dev, 0x5d, 0x80);
    assert(auravision_read(dev, 0x5e) == 0x50 && auravision_read(dev, 0x5f) == 0x7f);

    /* 11-bit memory clock counter: 60 MHz -> raw 257 (0x101). */
    auravision_write(dev, 0x28, 0x60);
    assert(!(auravision_read(dev, 0x28) & 0x80));
    auravision_write(dev, 0x28, 0x40);
    const uint8_t ctl = auravision_read(dev, 0x28);
    const uint16_t raw = (uint16_t) (((ctl & 0x07) << 8) | auravision_read(dev, 0x27));
    assert((ctl & 0x80) && raw == 257);

    /* Host memory window enable (14h bit 7). */
    assert(!auravision_mem_enabled(dev));
    auravision_write(dev, 0x14, 0x80);
    assert(auravision_mem_enabled(dev));
    auravision_write(dev, 0x14, 0x00);
    assert(!auravision_mem_enabled(dev));
}

static uint8_t slave_got[4];
static int     slave_count;

static uint8_t
slave_start(void *bus, uint8_t addr, uint8_t read, void *priv)
{
    (void) bus; (void) addr; (void) read; (void) priv;
    slave_count = 0;
    return 1;
}

static uint8_t
slave_write(void *bus, uint8_t addr, uint8_t data, void *priv)
{
    (void) bus; (void) addr; (void) priv;
    if (slave_count < 4)
        slave_got[slave_count++] = data;
    return 1;
}

static bool
i2c_byte(auravision_t *dev, uint8_t val)
{
    for (int bit = 7; bit >= 0; bit--) {
        const uint8_t sda = ((val >> bit) & 1) ? 0x08 : 0x00;

        auravision_write(dev, 0x34, sda);
        auravision_write(dev, 0x34, sda | 0x02);
        auravision_write(dev, 0x34, sda);
    }
    auravision_write(dev, 0x34, 0x08);
    auravision_write(dev, 0x34, 0x0a);
    const bool ack = !(auravision_read(dev, 0x34) & 0x20);
    auravision_write(dev, 0x34, 0x08);
    return ack;
}

static void
test_i2c(auravision_t *dev)
{
    auravision_reset(dev);
    assert((auravision_read(dev, 0x34) & 0x30) == 0x30);
    i2c_sethandler(auravision_i2c_bus(dev), 0x61, 1, slave_start, NULL, slave_write, NULL, NULL);
    auravision_write(dev, 0x34, 0x0a);
    auravision_write(dev, 0x34, 0x02);
    auravision_write(dev, 0x34, 0x00);
    assert(i2c_byte(dev, 0xc2) && i2c_byte(dev, 0x09) && i2c_byte(dev, 0x60));
    auravision_write(dev, 0x34, 0x02);
    auravision_write(dev, 0x34, 0x0a);
    assert(slave_count == 2 && slave_got[0] == 0x09 && slave_got[1] == 0x60);

    auravision_write(dev, 0x34, 0x02);
    auravision_write(dev, 0x34, 0x00);
    assert(!i2c_byte(dev, 0x9c));
    auravision_write(dev, 0x34, 0x0a);
}

static void
test_capture(auravision_t *dev)
{
    auravision_reset(dev);
    test_irq_state = false;
    auravision_set_irq(dev, irq_cb, NULL);
    input(dev, 0x8000, 0, 320, 240);
    auravision_write(dev, 0x84, 320 / 2 - 1);
    auravision_write(dev, 0x80, 0x07);
    auravision_write(dev, 0x60, 0x03); /* enable field 0/1 IRQs */
    auravision_write(dev, 0x61, 0x00);
    assert(!test_irq_state);
    auravision_field(dev, ramp_line, NULL, 640, 240);
    auravision_field_end(dev);
    assert((auravision_read(dev, 0x61) & 0x13) == 0x01); /* field 0 only, capture off */
    assert(test_irq_state);
    auravision_write(dev, 0x61, 0x00);
    assert(!test_irq_state);

    auravision_write(dev, 0x80, 0x05);
    assert(auravision_read(dev, 0x61) == 0x00);
    auravision_field(dev, ramp_line, NULL, 640, 240);
    auravision_field_end(dev);
    assert((auravision_read(dev, 0x61) & 0x13) == 0x12); /* field 1 + capture done */
    assert(test_irq_state);
    auravision_write(dev, 0x60, 0x00);
    assert(!test_irq_state);

    /* Two readings of the picture agree, the second after 30h bit 7. */
    static uint16_t first[320 * 241];
    auravision_write(dev, 0x30, 0x8e);
    auravision_write(dev, 0x30, 0x0e);
    for (int i = 0; i < 320 * 241; i++)
        first[i] = auravision_read_data(dev);
    auravision_write(dev, 0x30, 0x8e);
    auravision_write(dev, 0x30, 0x0e);
    for (int i = 0; i < 320 * 241; i++)
        assert(auravision_read_data(dev) == first[i]);
    /* Signed chroma toggle (39h bit 5) flips MSB of the chroma byte. */
    auravision_write(dev, 0x39, 0x3c);
    auravision_write(dev, 0x30, 0x8e);
    auravision_write(dev, 0x30, 0x0e);
    assert(auravision_read_data(dev) == (first[0] ^ 0x8000));
    auravision_write(dev, 0x39, 0x1c);
    /* The ramp rises along a line, and by 1 each 8 lines; the last repeats. */
    assert((first[300] & 0xff) > (first[20] & 0xff));
    assert(first[320 * 80 + 300] == first[300] + 10);
    assert(first[320 * 240 + 300] == first[320 * 239 + 300]);
    auravision_set_irq(dev, NULL, NULL);
}

/* A 640 x 480 picture from the host, over a window past dot 256. */
static void
test_host_picture(auravision_t *dev)
{
    auravision_reset(dev);
    input(dev, 0, 0, 320, 480);
    auravision_write(dev, 0x38, 0x23); /* the decoder's fields stay out */
    write16(dev, 0x3a, 639);
    write16(dev, 0x3c, 479);
    write16(dev, 0x40, 0);
    write16(dev, 0x44, 640);
    write16(dev, 0x48, 0);
    write16(dev, 0x4c, 480);
    auravision_write(dev, 0x30, 0x8e);
    auravision_write(dev, 0x30, 0x0e);
    for (int y = 0; y < 480; y++)
        for (int x = 0; x < 640; x++)
            auravision_write_data(dev, 0x8000 | ((y < 100) ? 235 : 16));
    auravision_write_data(dev, 0x80eb); /* one too many */

    window(dev, 300, 280, 200, 150, 0, 0);
    screen_fill(MAGENTA);
    auravision_mix(dev, &screen, 0, 0, 640, 480, PORCH_X, PORCH_Y);
    assert(screen.line[280][299] == MAGENTA && screen.line[279][300] == MAGENTA);
    assert(screen.line[280][300] == 0xffffff && screen.line[379][499] == 0xffffff);
    assert(screen.line[380][300] == 0x000000 && screen.line[429][499] == 0x000000);
    assert(screen.line[429][500] == MAGENTA && screen.line[430][499] == MAGENTA);
    auravision_restore(dev, &screen);
}

static void
test_overlay(auravision_t *dev)
{
    auravision_reset(dev);
    input(dev, 0x8000, 0, 320, 240);
    auravision_field(dev, halves_line, NULL, 640, 240);
    /* Frozen: the next field is not stored, and the checks below see the first. */
    auravision_write(dev, 0x38, 0x23);
    auravision_field(dev, ramp_line, NULL, 640, 240);
    window(dev, 100, 50, 320, 240, 0, 0);

    /* The key colour fills the window but for a corner another window covers. */
    screen_fill(DESK);
    for (int y = 40; y < 300; y++)
        for (int x = 90; x < 430; x++)
            screen.line[y][x] = (x < 120 && y < 60) ? DESK : MAGENTA;
    uint32_t *before = malloc((size_t) screen.w * screen.h * 4);
    memcpy(before, screen.dat, (size_t) screen.w * screen.h * 4);

    auravision_mix(dev, &screen, 0, 0, 640, 480, PORCH_X, PORCH_Y);
    assert(screen.line[50][120] == 0xffffff);
    assert(screen.line[289][100] == 0xffffff);
    assert((screen.line[100][419] & 0xff0000) > 0xf00000 && (screen.line[100][419] & 0xffff) < 0x0808);
    assert(screen.line[55][110] == DESK);     /* covered */
    assert(screen.line[49][200] == MAGENTA);  /* above, below, left and right */
    assert(screen.line[290][200] == MAGENTA);
    assert(screen.line[100][99] == MAGENTA);
    assert(screen.line[100][420] == MAGENTA);

    auravision_restore(dev, &screen);
    assert(!memcmp(before, screen.dat, (size_t) screen.w * screen.h * 4));
    auravision_restore(dev, &screen); /* harmless when there is nothing */
    assert(!memcmp(before, screen.dat, (size_t) screen.w * screen.h * 4));

    /* Dark magenta is not the key. */
    screen_fill(0x800080);
    auravision_mix(dev, &screen, 0, 0, 640, 480, PORCH_X, PORCH_Y);
    assert(screen.line[100][200] == 0x800080);

    /* Off: held in reset, or the output disabled. */
    screen_fill(MAGENTA);
    auravision_write(dev, 0x97, 0xe0);
    auravision_mix(dev, &screen, 0, 0, 640, 480, PORCH_X, PORCH_Y);
    assert(screen.line[100][200] == MAGENTA);
    auravision_write(dev, 0x97, 0x80);
    auravision_mix(dev, &screen, 0, 0, 640, 480, PORCH_X, PORCH_Y);
    assert(screen.line[100][200] == MAGENTA);
    free(before);
}

static void
test_scale_and_edges(auravision_t *dev)
{
    /* 640 x 240 scaled to 320 x 240, then doubled both ways. */
    auravision_reset(dev);
    input(dev, 0x8000, 0, 320, 240);
    auravision_field(dev, ramp_line, NULL, 640, 240);
    window(dev, 0, 0, 640, 480, 1024, 1024);
    screen_fill(MAGENTA);
    auravision_mix(dev, &screen, 0, 0, 640, 480, PORCH_X, PORCH_Y);
    assert(screen.line[0][0] == 0x000000);
    /* sample 320, line 0: luma 96 */
    assert((screen.line[0][320] & 0xff) == ((96 - 16) * 298 + 128) >> 8);
    assert(screen.line[0][320] == screen.line[1][321]);
    assert((screen.line[479][0] & 0xff) == (29 * 298 + 128) >> 8);
    auravision_restore(dev, &screen);
    assert(screen.line[479][639] == MAGENTA);

    /* Partly off the screen on each side. */
    window(dev, -20, -10, 700, 600, 1024, 1024);
    auravision_mix(dev, &screen, 0, 0, 640, 480, PORCH_X, PORCH_Y);
    auravision_restore(dev, &screen);
    for (int i = 0; i < screen.w * screen.h; i++)
        assert(screen.dat[i] == MAGENTA);
}

static void
test_vsync(auravision_t *dev)
{
    static monitor_t monitor;

    monitor.mon_total_lines = 525;
    monitor.mon_back_porch_x = PORCH_X;
    monitor.mon_back_porch_y = PORCH_Y;
    auravision_reset(dev);
    auravision_set_monitor(dev, &monitor);
    assert(mixer && mixer_priv == dev);
    assert(!auravision_in_vsync(dev));
    for (int i = 0; i < 3; i++) {
        now_us += 16683;
        mixer->mix(&screen, 0, 0, 640, 480, mixer_priv);
        assert(auravision_in_vsync(dev));
        assert(auravision_read(dev, 0xd3) == 0x02);
        mixer->restore(&screen, mixer_priv);
    }
    now_us += 200;
    assert(!auravision_in_vsync(dev));
    assert(auravision_read(dev, 0xd3) == 0x00);

    /* Verify 11-bit inverse VGA clock counter matches the driver's formula:
       640x480@59.94Hz (800 * 525 / 16683 us = 25.175 MHz) -> raw ~672 at /1. */
    monitor.mon_total_dots = 800;
    auravision_set_dots(dev, 800);
    auravision_write(dev, 0x95, 0x20);
    auravision_write(dev, 0x98, 0x00);
    auravision_write(dev, 0x28, 0x20);
    auravision_write(dev, 0x28, 0x00);
    {
        const uint16_t raw  = (uint16_t) (((auravision_read(dev, 0x28) & 7) << 8) | auravision_read(dev, 0x27));
        const uint64_t meas = (66000000ULL * 256ULL) / (raw - 1);
        assert(meas >= 25000000ULL && meas <= 25400000ULL);
    }

    /* The PLL set to 400 dots of the display's 800: twice the width. */
    auravision_set_dots(dev, 400);
    input(dev, 0, 0, 640, 240);
    auravision_field(dev, halves_line, NULL, 640, 240);
    window(dev, 0, 0, 100, 100, 0, 0);
    screen_fill(MAGENTA);
    mixer->mix(&screen, 0, 0, 640, 480, mixer_priv);
    assert(screen.line[50][47] == MAGENTA && screen.line[50][48] == 0xffffff);
    assert(screen.line[50][247] == 0xffffff && screen.line[50][248] == MAGENTA);
    mixer->restore(&screen, mixer_priv);
    /* No overlay, another key colour, and window-key (always) mode. */
    auravision_set_key(dev, -1);
    mixer->mix(&screen, 0, 0, 640, 480, mixer_priv);
    assert(screen.line[50][100] == MAGENTA);
    auravision_set_key(dev, 2);
    screen.line[50][100] = 0x00ff00;
    mixer->mix(&screen, 0, 0, 640, 480, mixer_priv);
    assert(screen.line[50][100] == 0xffffff && screen.line[50][101] == MAGENTA);
    mixer->restore(&screen, mixer_priv);
    auravision_set_key(dev, AURAVISION_KEY_ALWAYS);
    screen_fill(DESK);
    mixer->mix(&screen, 0, 0, 640, 480, mixer_priv);
    assert(screen.line[50][47] == DESK && screen.line[50][48] == 0xffffff);
    mixer->restore(&screen, mixer_priv);

    auravision_set_dots(dev, 800);

    /* 95h prescaler /1../4 (20h, 28h, 30h, 38h) and 98h bit 7 (/2). */
    auravision_set_key(dev, 5);
    static const struct {
        uint8_t r95;
        uint8_t r98;
        int     dots;
    } modes[] = {
        { 0x20, 0x00, 1 },
        { 0x28, 0x00, 2 },
        { 0x30, 0x00, 3 },
        { 0x38, 0x00, 4 },
        { 0x00, 0x80, 2 },
    };
    for (size_t i = 0; i < sizeof(modes) / sizeof(modes[0]); i++) {
        const int dots  = modes[i].dots;
        const int left  = (PORCH_X - 11 + 100) / dots;
        const int right = left + 200 / dots - 1;

        auravision_write(dev, 0x95, modes[i].r95);
        auravision_write(dev, 0x98, modes[i].r98);
        assert(auravision_read(dev, 0xd0) + (auravision_read(dev, 0xd1) << 8) == 800 / dots - 1);
        auravision_write(dev, 0xb0, left & 0xff);
        auravision_write(dev, 0xb4, right & 0xff);
        auravision_write(dev, 0xb5, (((left >> 8) & 7) << 5) | ((right >> 8) & 7));
        screen_fill(MAGENTA);
        mixer->mix(&screen, 0, 0, 640, 480, mixer_priv);
        const int first = left * dots + 11 - PORCH_X;
        const int last  = (right + 1) * dots + 11 - PORCH_X;
        assert(screen.line[50][first - 1] == MAGENTA && screen.line[50][first] == 0xffffff);
        assert(screen.line[50][last - 1] == 0xffffff && screen.line[50][last] == MAGENTA);
        mixer->restore(&screen, mixer_priv);
    }

    /* Viewport origin (A8h/AAh/ABh) shifted left of display clip window. */
    auravision_write(dev, 0x95, 0x20);
    auravision_write(dev, 0x98, 0x00);
    window(dev, 0, 0, 320, 240, 0, 0);
    {
        /* Place viewport origin 320 px left of screen x=0 (wrapped by HCOUNT):
           red right half of halves_line should now appear at x=0! */
        const int orig_x = (PORCH_X - 11 - 320) + 799;
        const int orig_y = PORCH_Y;
        auravision_write(dev, 0xa8, orig_y & 0xff);
        auravision_write(dev, 0xaa, orig_x & 0xff);
        auravision_write(dev, 0xab, (((orig_y >> 8) & 3) << 6) | ((orig_x >> 8) & 7));
        screen_fill(MAGENTA);
        mixer->mix(&screen, 0, 0, 640, 480, mixer_priv);
        assert((screen.line[50][0] & 0xff0000) > 0xf00000 && (screen.line[50][0] & 0xffff) < 0x0808);
        mixer->restore(&screen, mixer_priv);
    }

    auravision_set_monitor(dev, NULL);
    assert(!mixer);
}

int
main(void)
{
    screen.w   = 640;
    screen.h   = 480;
    screen.dat = malloc(640 * 480 * 4);
    for (int y = 0; y < 480; y++)
        screen.line[y] = &screen.dat[y * 640];

    auravision_t *dev = auravision_init();
    test_registers(dev);
    test_i2c(dev);
    test_capture(dev);
    test_overlay(dev);
    test_host_picture(dev);
    test_scale_and_edges(dev);
    test_vsync(dev);
    auravision_close(dev);
    free(screen.dat);
    printf("AuraVision: registers, I2C, overlay, scaling and sync\n");
    return 0;
}
