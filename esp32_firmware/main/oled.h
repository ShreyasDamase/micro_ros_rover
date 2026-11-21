#pragma once
#include <stdbool.h>

// 128x64 OLED on I2C (GPIO21 SDA, GPIO22 SCL). SH1106 by default.
bool oled_init(void);                              // false if no display found
void oled_clear(void);                             // clear the framebuffer
void oled_text(int line, const char *s);           // line 0..7, 21 chars max
void oled_flush(void);                             // send framebuffer to the screen
