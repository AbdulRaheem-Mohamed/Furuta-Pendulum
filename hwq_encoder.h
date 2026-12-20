#ifndef HWQ_ENCODER_H
#define HWQ_ENCODER_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Fast quadrature encoder driver for Arduino Mega 2560.
 * Same API as the ESP32 hwq_encoder block:
 *   hwq_init(ch, pinA, pinB)  - attach interrupts with INPUT_PULLUP
 *   hwq_read(ch)              - atomic int32 quadrature count
 *   hwq_missed(ch)            - count of skipped/illegal transitions (should stay 0)
 *
 * On Mega 2560, D18=PD3 (INT3) and D19=PD2 (INT2) are read directly from PIND
 * in 2 CPU cycles (~0.125 us) for maximum speed and zero missed edges.
 */
void    hwq_init(int32_t ch, int32_t pinA, int32_t pinB);
int32_t hwq_read(int32_t ch);
int32_t hwq_missed(int32_t ch);

#ifdef __cplusplus
}
#endif

#endif /* HWQ_ENCODER_H */
