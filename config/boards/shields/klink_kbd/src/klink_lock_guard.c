/*
 * KBD Lock guard: after the keyboard is locked (soft off), only an unlock
 * combination wakes it up for real.
 *
 * Soft off is nRF52 System OFF, and the only way out is a press of the wake
 * key (F, see wakeup_scan in common.overlay), which resets the chip. A key
 * pressed by accident in a bag therefore boots the keyboard. On a boot that
 * follows a lock, every key press is swallowed until UNLOCK_KEYS (and no other
 * key) have been held for UNLOCK_HOLD_MS. If that does not happen within
 * UNLOCK_WINDOW_MS, the keyboard locks itself again.
 *
 * Wake from idle deep sleep (CONFIG_ZMK_SLEEP) is also System OFF, so the two
 * are told apart by a marker in GPREGRET2, which survives System OFF but is
 * cleared by a power-on reset. Switching the battery off and on always boots
 * the keyboard unlocked.
 *
 * With USB power present there is no guarding: someone plugged the keyboard
 * into something, so the wake isn't a key pressed by accident in a bag. Any
 * USB power counts, a host as well as a charger, power bank or charge-only
 * cable. Without this, a lock with the cable in left a keyboard that
 * enumerates on USB but swallows every key and doesn't advertise, and the
 * marker survives everything but a full power off (battery off and cable
 * out), including the bootloader and reflashing. USB power arriving while
 * guarding unlocks too, and is checked once more right before locking again.
 *
 * While guarding, Bluetooth advertising is held back, so no host can connect
 * before the unlock. ZMK's last advertising request is replayed on unlock.
 *
 * Before any System OFF, the key matrix columns are driven explicitly. The
 * columns sit behind a 595 shift register on SPI. ZMK suspends the SPI bus
 * before it sets up the wake source, and the matrix keeps writing the 595
 * after that: each write still pulses chip select, which latches whatever the
 * shift register holds, while clock and data float in their sleep state. The
 * columns then end up in a state no one chose, e.g. shifted by one so that G
 * wakes instead of F, or all inactive so that nothing wakes until a power-on
 * reset. So the SPI bus is kept up until System OFF, both key scanners are
 * stopped, and only then are the columns and the rows' wake sense set.
 *
 * All hooks are linker wraps (see CMakeLists.txt): ZMK raises no event before
 * soft off or advertising, and our event listeners run after the keymap's, too
 * late to swallow a key press.
 */

#include <zephyr/init.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/pm/device.h>
#include <zephyr/sys/poweroff.h>
#include <hal/nrf_gpio.h>
#include <hal/nrf_power.h>
#include <soc.h>

#include <zmk/activity.h>
#include <zmk/events/activity_state_changed.h>
#include <zmk/events/position_state_changed.h>
#include <zmk/events/usb_conn_state_changed.h>
#include <zmk/matrix_transform.h>
#include <zmk/physical_layouts.h>
#include <zmk/pm.h>

LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

#define LOCK_GPREGRET 1 // GPREGRET2; the bootloader uses GPREGRET
#define LOCK_MAGIC 0x4C

#define UNLOCK_HOLD_MS 1000
#define UNLOCK_WINDOW_MS 5000

struct matrix_key {
    uint8_t row;
    uint8_t col;
};

// Matrix row/column, the same on every layout: F and J.
static const struct matrix_key unlock_keys[] = {{2, 4}, {2, 7}};
// Must match wakeup_scan in common.overlay.
static const struct matrix_key wake_key = {2, 4};

static bool guarding;
static bool relock_pending;
static uint64_t held;       // positions currently held
static uint64_t swallowed;  // positions whose press was swallowed, until released

int __real_zmk_pm_soft_off(void);
int __real_raise_zmk_position_state_changed(struct zmk_position_state_changed ev);
int __real_bt_le_adv_start(const struct bt_le_adv_param *param, const struct bt_data *ad,
                           size_t ad_len, const struct bt_data *sd, size_t sd_len);
int __real_bt_le_adv_stop(void);

// Advertising requested by ZMK while guarding. The param is copied because ZMK
// passes a compound literal; ad/sd point at ZMK's static data.
static K_MUTEX_DEFINE(adv_lock);
static bool adv_pending;
static struct bt_le_adv_param adv_param;
static const struct bt_data *adv_ad, *adv_sd;
static size_t adv_ad_len, adv_sd_len;

int __wrap_bt_le_adv_start(const struct bt_le_adv_param *param, const struct bt_data *ad,
                           size_t ad_len, const struct bt_data *sd, size_t sd_len) {
    k_mutex_lock(&adv_lock, K_FOREVER);
    if (guarding) {
        adv_pending = true;
        adv_param = *param;
        adv_ad = ad;
        adv_ad_len = ad_len;
        adv_sd = sd;
        adv_sd_len = sd_len;
        k_mutex_unlock(&adv_lock);
        LOG_DBG("Lock guard: holding back advertising");
        return 0;
    }
    k_mutex_unlock(&adv_lock);
    return __real_bt_le_adv_start(param, ad, ad_len, sd, sd_len);
}

int __wrap_bt_le_adv_stop(void) {
    k_mutex_lock(&adv_lock, K_FOREVER);
    adv_pending = false;
    k_mutex_unlock(&adv_lock);
    return __real_bt_le_adv_stop();
}

static void unlock(void) {
    k_mutex_lock(&adv_lock, K_FOREVER);
    guarding = false;
    bool start = adv_pending;
    adv_pending = false;
    k_mutex_unlock(&adv_lock);

    if (start) {
        int err = __real_bt_le_adv_start(&adv_param, adv_ad, adv_ad_len, adv_sd, adv_sd_len);
        if (err < 0 && err != -EALREADY) {
            LOG_ERR("Lock guard: failed to start advertising (%d)", err);
        }
    }
}

#define KSCAN_NODE DT_NODELABEL(kscan0)
#define WAKE_NODE DT_NODELABEL(wakeup_scan)

#define COL_BIT(node, prop, idx) | BIT(DT_GPIO_PIN_BY_IDX(node, prop, idx))
#define ROW_PSEL(node, prop, idx) NRF_DT_GPIOS_TO_PSEL_BY_IDX(node, prop, idx),

// All matrix columns are active-low outputs of the shift register.
static const struct device *shifter = DEVICE_DT_GET(DT_GPIO_CTLR(WAKE_NODE, col_gpios));
static const gpio_port_pins_t col_mask = 0 DT_FOREACH_PROP_ELEM(KSCAN_NODE, col_gpios, COL_BIT);
static const gpio_port_pins_t wake_col = BIT(DT_GPIO_PIN(WAKE_NODE, col_gpios));
static const uint32_t rows[] = {DT_FOREACH_PROP_ELEM(KSCAN_NODE, row_gpios, ROW_PSEL)};
static const uint32_t wake_row = NRF_DT_GPIOS_TO_PSEL(WAKE_NODE, row_gpios);

// Drive the given columns active and the rest inactive. Needs the SPI bus up.
static void drive_columns(gpio_port_pins_t active) {
    int err = gpio_port_set_masked_raw(shifter, col_mask, col_mask & ~active);
    if (err < 0) {
        LOG_ERR("Lock guard: failed to set wake columns (%d)", err);
    }
}

// Keep the bus to the 595 up until System OFF, so every write to it is real.
// A locked device is skipped by ZMK's suspend loops. Never undone: the next
// step is System OFF, which ends in a reset.
static void keep_spi_up(void) { pm_device_state_lock(DEVICE_DT_GET(DT_BUS(DT_NODELABEL(shifter)))); }

int __wrap_zmk_pm_soft_off(void) {
    nrf_power_gpregret_set(NRF_POWER, LOCK_GPREGRET, LOCK_MAGIC);
    keep_spi_up();
    int err = __real_zmk_pm_soft_off();
    if (err < 0) {
        nrf_power_gpregret_set(NRF_POWER, LOCK_GPREGRET, 0);
    }
    return err;
}

static uint64_t key_mask(const struct matrix_key *keys, size_t len) {
    struct zmk_physical_layout const *const *layouts;
    size_t count = zmk_physical_layouts_get_list(&layouts);
    int selected = zmk_physical_layouts_get_selected();
    uint64_t mask = 0;

    if (selected < 0 || selected >= count) {
        return 0;
    }
    for (size_t i = 0; i < len; i++) {
        int32_t pos = zmk_matrix_transform_row_column_to_position(
            layouts[selected]->matrix_transform, keys[i].row, keys[i].col);
        if (pos >= 0 && pos < 64) {
            mask |= BIT64(pos);
        }
    }
    return mask;
}

// Any USB power ends guarding, see the top of this file. Returns whether it did.
static bool unlock_if_usb_power(void) {
    if (!nrf_power_usbregstatus_vbusdet_get(NRF_POWER)) {
        return false;
    }
    LOG_INF("Lock guard: USB power, unlocking");
    nrf_power_gpregret_set(NRF_POWER, LOCK_GPREGRET, 0);
    relock_pending = false;
    unlock();
    return true;
}

static void relock(void) {
    // A cable plugged in just before the deadline: its USB event may not
    // have been handled yet.
    if (unlock_if_usb_power()) {
        return;
    }
    // The wake key is a level-triggered wake source: going off while it is
    // held would wake straight back up. Wait for its release instead.
    if (held & key_mask(&wake_key, 1)) {
        relock_pending = true;
        return;
    }
    LOG_INF("Lock guard: no unlock combination, locking again");
    int err = zmk_pm_soft_off();
    if (err < 0) {
        // Still on: unlock rather than leave a keyboard that swallows every key.
        LOG_ERR("Lock guard: failed to lock again (%d), unlocking", err);
        unlock();
    }
}

static void unlock_work_cb(struct k_work *work) {
    uint64_t combo = key_mask(unlock_keys, ARRAY_SIZE(unlock_keys));

    if (guarding && combo != 0 && held == combo) {
        LOG_INF("Lock guard: unlocked");
        nrf_power_gpregret_set(NRF_POWER, LOCK_GPREGRET, 0);
        unlock();
    }
}

static K_WORK_DELAYABLE_DEFINE(unlock_work, unlock_work_cb);

static void window_work_cb(struct k_work *work);

static K_WORK_DELAYABLE_DEFINE(window_work, window_work_cb);

static void window_work_cb(struct k_work *work) {
    if (!guarding) {
        return;
    }
    // The unlock combination is being held: let the hold finish.
    if (k_work_delayable_is_pending(&unlock_work)) {
        k_work_schedule(&window_work, K_MSEC(UNLOCK_HOLD_MS));
        return;
    }
    relock();
}

int __wrap_raise_zmk_position_state_changed(struct zmk_position_state_changed ev) {
    if (ev.position >= 64) {
        return guarding ? 0 : __real_raise_zmk_position_state_changed(ev);
    }

    uint64_t bit = BIT64(ev.position);

    if (ev.state) {
        held |= bit;
    } else {
        held &= ~bit;
    }

    if (!guarding) {
        // Releases of keys pressed while guarding were never seen by the keymap.
        if (!ev.state && (swallowed & bit)) {
            swallowed &= ~bit;
            return 0;
        }
        return __real_raise_zmk_position_state_changed(ev);
    }

    if (ev.state) {
        swallowed |= bit;
    } else {
        swallowed &= ~bit;
    }

    if (relock_pending) {
        if (!(held & key_mask(&wake_key, 1))) {
            relock_pending = false;
            relock();
        }
        return 0;
    }

    uint64_t combo = key_mask(unlock_keys, ARRAY_SIZE(unlock_keys));
    if (combo != 0 && held == combo) {
        k_work_reschedule(&unlock_work, K_MSEC(UNLOCK_HOLD_MS));
    } else {
        k_work_cancel_delayable(&unlock_work);
    }
    return 0;
}

// Decide before any driver starts scanning keys. VBUS (any USB power) is read
// from the POWER peripheral directly: ZMK's USB status isn't known this early.
static int lock_guard_early_init(void) {
    guarding = (nrf_power_gpregret_get(NRF_POWER, LOCK_GPREGRET) == LOCK_MAGIC);
    if (guarding && nrf_power_usbregstatus_vbusdet_get(NRF_POWER)) {
        nrf_power_gpregret_set(NRF_POWER, LOCK_GPREGRET, 0);
        guarding = false;
    }
    return 0;
}

SYS_INIT(lock_guard_early_init, PRE_KERNEL_1, 0);

// Timers and work queues are only usable later.
// ZMK raises ZMK_ACTIVITY_SLEEP right before idle deep sleep, still with SPI up.
static int activity_state_listener(const zmk_event_t *eh) {
    struct zmk_activity_state_changed *ev = as_zmk_activity_state_changed(eh);
    if (ev == NULL || ev->state != ZMK_ACTIVITY_SLEEP) {
        return ZMK_EV_EVENT_BUBBLE;
    }

    if (guarding) {
        // Swallowed presses don't count as activity, so this happens 30 min
        // into guarding while keys are held. Lock rather than idle sleep: if
        // F is held it wakes straight back up, which is still recoverable.
        if (!unlock_if_usb_power()) {
            LOG_INF("Lock guard: idle while guarding, locking again");
            zmk_pm_soft_off();
        }
        return ZMK_EV_EVENT_BUBBLE;
    }

    keep_spi_up();
    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(klink_lock_guard, activity_state_listener);
ZMK_SUBSCRIPTION(klink_lock_guard, zmk_activity_state_changed);

// USB power (host, charger, power bank, charge-only cable) arriving while
// guarding: unlock, see the top of this file.
static int usb_conn_listener(const zmk_event_t *eh) {
    if (guarding) {
        unlock_if_usb_power();
    }
    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(klink_lock_guard_usb, usb_conn_listener);
ZMK_SUBSCRIPTION(klink_lock_guard_usb, zmk_usb_conn_state_changed);

FUNC_NORETURN void __real_sys_poweroff(void);

static const struct gpio_dt_spec leds[] = {
    GPIO_DT_SPEC_GET(DT_ALIAS(indicator_r), gpios),
    GPIO_DT_SPEC_GET(DT_ALIAS(indicator_g), gpios),
    GPIO_DT_SPEC_GET(DT_ALIAS(indicator_b), gpios),
};

// Last step of both KBD Lock and idle sleep.
FUNC_NORETURN void __wrap_sys_poweroff(void) {
    bool locked = nrf_power_gpregret_get(NRF_POWER, LOCK_GPREGRET) == LOCK_MAGIC;

    // Stop both scanners so nothing writes the 595 after us. A suspended
    // matrix doesn't touch the columns (the 595 can't disconnect a pin).
    pm_device_action_run(DEVICE_DT_GET(KSCAN_NODE), PM_DEVICE_ACTION_SUSPEND);
    pm_device_action_run(DEVICE_DT_GET(WAKE_NODE), PM_DEVICE_ACTION_SUSPEND);

    // Only F wakes from KBD Lock (see wakeup_scan in common.overlay), any key
    // from idle sleep. SPI is still up (see keep_spi_up).
    drive_columns(locked ? wake_col : col_mask);

    // With interrupts off nothing can undo this; a key already held makes
    // System OFF wake straight back up.
    (void)irq_lock();

    // System OFF keeps GPIO outputs, so a lit indicator would stay lit.
    for (size_t i = 0; i < ARRAY_SIZE(leds); i++) {
        gpio_pin_set_dt(&leds[i], 0);
    }

    if (locked) {
        nrf_gpio_cfg_sense_input(wake_row, NRF_GPIO_PIN_PULLUP, NRF_GPIO_PIN_SENSE_LOW);
    } else {
        for (size_t i = 0; i < ARRAY_SIZE(rows); i++) {
            nrf_gpio_cfg_sense_input(rows[i], NRF_GPIO_PIN_PULLUP, NRF_GPIO_PIN_SENSE_LOW);
        }
    }
    __real_sys_poweroff();
}

static int lock_guard_init(void) {
    if (guarding) {
        LOG_INF("Lock guard: woke from KBD Lock, waiting for unlock combination");
        k_work_schedule(&window_work, K_MSEC(UNLOCK_WINDOW_MS));
    }
    return 0;
}

SYS_INIT(lock_guard_init, APPLICATION, CONFIG_APPLICATION_INIT_PRIORITY);
