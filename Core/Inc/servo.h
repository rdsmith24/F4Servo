#ifndef SERVO_H
#define SERVO_H

#include <stdint.h>

void     servo_init        (void);
void     servo_set_angle   (uint8_t angle_deg);    /* 0–180 */
uint8_t  servo_get_angle   (void);
uint16_t servo_angle_to_us (uint8_t angle_deg);    /* returns CCR value */

#endif /* SERVO_H */
