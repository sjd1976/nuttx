/* arch/arm/src/sta206x/sta206x_pmic.h */

#ifndef __ARCH_ARM_SRC_STA206X_STA206X_PMIC_H
#define __ARCH_ARM_SRC_STA206X_STA206X_PMIC_H

#include <stdint.h>

int sta206x_pmic_read(uint8_t reg);
int sta206x_pmic_write(uint8_t reg, uint8_t val);
int sta206x_pmic_adc(uint8_t cfg);              /* raw 10-bit or -errno */
int sta206x_pmic_touch(int ch);                 /* 0 = X, 1 = Y, 2 = Z  */
void sta206x_pmic_touch_end(void);              /* ADC off, pen-detect standby */

int sta206x_touch_initialize(void);
int sta206x_backlight_initialize(void);
int sta206x_power_initialize(void);

#endif
