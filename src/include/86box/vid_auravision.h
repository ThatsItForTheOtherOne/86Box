/*
 * 86Box    A hypervisor and IBM PC system emulator that specializes in
 *          running old operating systems and software designed for IBM
 *          PC systems and compatibles from 1981 through fairly recent
 *          system designs based on the PCI bus.
 *
 *          This file is part of the 86Box distribution.
 *
 *          AuraVision VxP500 family video processor.
 */
#ifndef EMU_VID_AURAVISION_H
#define EMU_VID_AURAVISION_H

#include <stdbool.h>
#include <stdint.h>
#include <86box/video.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct auravision_t auravision_t;

/* Fills one line of the decoder's active picture, YUYV; false for none. */
typedef bool (*auravision_line_t)(void *priv, int line, uint8_t *yuyv);

/* Called when the chip's interrupt output changes state. */
typedef void (*auravision_irq_t)(void *priv, bool active);

auravision_t *auravision_init(void);
void          auravision_close(auravision_t *dev);
void          auravision_reset(auravision_t *dev);

/* The bus on the chip's I2C pins (register 34h). */
void *auravision_i2c_bus(auravision_t *dev);

uint8_t auravision_read(auravision_t *dev, uint8_t reg);
void    auravision_write(auravision_t *dev, uint8_t reg, uint8_t val);

/* Registers a callback for the chip's interrupt line (registers 60h/61h). */
void auravision_set_irq(auravision_t *dev, auravision_irq_t irq, void *priv);

/* Whether the host memory window is enabled (register 14h bit 7). */
bool auravision_mem_enabled(const auravision_t *dev);

/* A field from the video decoder: width samples (at most 1024) and lines of
   active picture. */
void auravision_field(auravision_t *dev, auravision_line_t line, void *priv, int width, int lines);

/* The end of a field, with a signal or without: finishes a capture. */
void auravision_field_end(auravision_t *dev);
/* The next 16 bits of the captured picture. */
uint16_t auravision_read_data(auravision_t *dev);

/* The next 16 bits of a picture from the host, shown once it is complete. */
void auravision_write_data(auravision_t *dev, uint16_t val);

/* Dots per line of the display, as counted by the host card's PLL. */
void auravision_set_dots(auravision_t *dev, int dots);
/* The colour the host card shows the picture over: red, green and blue in bits
   2-0, >= 8 to show unconditionally inside the window, or -1 for display only. */
#define AURAVISION_KEY_ALWAYS 8
void auravision_set_key(auravision_t *dev, int key);
/* Whether the display is in vertical sync. */
bool auravision_in_vsync(const auravision_t *dev);

/* The display's refresh period, 0 before it is known. */
uint64_t auravision_frame_us(const auravision_t *dev);

/* The display the chip's output is mixed into; NULL for none. */
void auravision_set_monitor(auravision_t *dev, monitor_t *monitor);

/* The overlay itself, with an auravision_t as priv and the back porches of
   the display's sync (see monitor_t). auravision_set_monitor() installs it. */
void auravision_mix(auravision_t *dev, bitmap_t *target, int x, int y, int w, int h,
                    int back_porch_x, int back_porch_y);
void auravision_restore(auravision_t *dev, bitmap_t *target);

#ifdef __cplusplus
}
#endif

#endif /* EMU_VID_AURAVISION_H */
