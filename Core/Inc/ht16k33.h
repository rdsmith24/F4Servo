#ifndef HT16K33_H
#define HT16K33_H

#include <stdint.h>

#define HT16K33_ADDR   0x70u   /* verify A0–A2 pin strapping on your board */

void ht16k33_init            (void);
void ht16k33_set_brightness  (uint8_t level);      /* 0–15 */
void ht16k33_display_angle   (uint8_t angle_deg);  /* renders 0–180 */
void ht16k33_clear           (void);

#endif /* HT16K33_H */
