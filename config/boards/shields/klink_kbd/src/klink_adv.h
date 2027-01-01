/*
 * Holding back Bluetooth advertising, see klink_adv.c.
 */

#pragma once

#include <stdbool.h>

// Hold back advertising while the KBD Lock guard is active.
void klink_adv_set_locked(bool locked);

// Whether advertising is held back because the keyboard is used over USB.
bool klink_adv_held_for_usb(void);
