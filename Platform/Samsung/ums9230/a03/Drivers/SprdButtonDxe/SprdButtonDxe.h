/** @file
  SprdButtonDxe.h

  Infinix Smart 8 (X6525) / UMS9230 hardware button GPIOs (verified from live DT):
    - Power   : PMIC EIC pin 1  (active low)  -> 0x140 + 1 = 0x141
    - Vol+    : PMIC EIC pin 4  (active high) -> 0x140 + 4 = 0x144
    - Vol-    : AP GPIO pin 124 (active low)  -> 0x7C

  SPDX-License-Identifier: GPL-2.0-only
**/

#ifndef _SPRD_BUTTON_DXE_H_
#define _SPRD_BUTTON_DXE_H_

#define GPIO_KEY_VOLUP       0x144
#define GPIO_KEY_VOLDOWN     0x7C
#define GPIO_KEY_POWER       0x141

#endif /* _SPRD_BUTTON_DXE_H_ */
