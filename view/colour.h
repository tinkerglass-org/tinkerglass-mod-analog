// SPDX-License-Identifier: MIT
#ifndef ANALOG_COLOUR_H
#define ANALOG_COLOUR_H

/* Zero initialisation restores the original picture. Gains are offsets from 100%. */
typedef struct {
    int preserve_hue, reduce_rainbows;
    int saturation, contrast, shadows, highlights;
    int black;     /* input black point above 16, in video levels: a greyish black becomes 16 */
    int midtones;  /* percent: negative darkens the middle greys, positive brightens them; black and white stay */
    int shift;   /* horizontal displacement of colour in 640-wide pixels, positive right */
} cvbs_colour_t;

#endif
