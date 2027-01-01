/*
 * Holds back Bluetooth advertising when nobody should connect:
 * - while the KBD Lock guard is active (see klink_lock_guard.c);
 * - while USB is the selected output and a USB host is connected.
 *
 * ZMK advertises whenever the active profile has no connection, also when the
 * keyboard is used over USB. An existing connection is left alone: this only
 * stops the search for a new one.
 *
 * "USB host is connected" is the same check ZMK uses to pick the output, so on
 * a charger or power bank Bluetooth still works with USB selected. Right after
 * boot the host hasn't enumerated the keyboard yet. With USB power present,
 * advertising is then held for up to BOOT_GRACE_MS.
 *
 * ZMK has no getter for the selected output (only for the one in use, which is
 * USB too while Bluetooth is selected but not connected yet), so it is read
 * from ZMK's saved setting at boot and followed from there.
 *
 * The hooks are linker wraps (see CMakeLists.txt): ZMK raises no event before
 * advertising or when the selected output changes.
 */

#include <zephyr/init.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/settings/settings.h>
#include <hal/nrf_power.h>

#include <zmk/ble.h>
#include <zmk/endpoints.h>
#include <zmk/event_manager.h>
#include <zmk/events/usb_conn_state_changed.h>
#include <zmk/usb.h>

#include "klink_adv.h"

LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

#define BOOT_GRACE_MS 5000
// USB drops out briefly during a bus reset: don't start advertising for that.
#define USB_LOST_DELAY_MS 500

int __real_bt_le_adv_start(const struct bt_le_adv_param *param, const struct bt_data *ad,
                           size_t ad_len, const struct bt_data *sd, size_t sd_len);
int __real_bt_le_adv_stop(void);
int __real_zmk_endpoints_select_transport(enum zmk_transport transport);
int __real_zmk_endpoints_toggle_transport(void);

static volatile bool held_for_lock;
static volatile bool held_for_usb;
static enum zmk_transport selected_output = ZMK_TRANSPORT_USB; // ZMK's default

// Last advertising requested by ZMK. The param is copied because ZMK passes a
// compound literal; ad/sd point at ZMK's static data.
static K_MUTEX_DEFINE(adv_lock);
static bool adv_wanted;
static struct bt_le_adv_param adv_param;
static const struct bt_data *adv_ad, *adv_sd;
static size_t adv_ad_len, adv_sd_len;

static bool is_held(void) { return held_for_lock || held_for_usb; }

bool klink_adv_held_for_usb(void) { return held_for_usb; }

// Make the radio match is_held().
static void apply_work_cb(struct k_work *work) {
    k_mutex_lock(&adv_lock, K_FOREVER);
    bool wanted = adv_wanted;
    struct bt_le_adv_param param = adv_param;
    k_mutex_unlock(&adv_lock);

    if (!wanted) {
        return;
    }
    if (is_held()) {
        int err = __real_bt_le_adv_stop();
        if (err < 0) {
            LOG_ERR("Failed to hold back advertising (%d)", err);
        }
        return;
    }
    // ZMK doesn't call stop when a connection ends the advertising, so the
    // last request can be outdated. This is ZMK's own condition to advertise.
    if (zmk_ble_active_profile_is_connected()) {
        return;
    }
    int err = __real_bt_le_adv_start(&param, adv_ad, adv_ad_len, adv_sd, adv_sd_len);
    if (err < 0 && err != -EALREADY) {
        LOG_ERR("Failed to start held back advertising (%d)", err);
    }
}

static K_WORK_DEFINE(apply_work, apply_work_cb);

int __wrap_bt_le_adv_start(const struct bt_le_adv_param *param, const struct bt_data *ad,
                           size_t ad_len, const struct bt_data *sd, size_t sd_len) {
    k_mutex_lock(&adv_lock, K_FOREVER);
    adv_wanted = true;
    adv_param = *param;
    adv_ad = ad;
    adv_ad_len = ad_len;
    adv_sd = sd;
    adv_sd_len = sd_len;
    k_mutex_unlock(&adv_lock);

    if (is_held()) {
        LOG_DBG("Holding back advertising");
        return 0;
    }
    int err = __real_bt_le_adv_start(param, ad, ad_len, sd, sd_len);
    if (is_held()) {
        // The hold began during the start, on another thread.
        k_work_submit(&apply_work);
    }
    return err;
}

int __wrap_bt_le_adv_stop(void) {
    k_mutex_lock(&adv_lock, K_FOREVER);
    adv_wanted = false;
    k_mutex_unlock(&adv_lock);
    return __real_bt_le_adv_stop();
}

void klink_adv_set_locked(bool locked) {
    held_for_lock = locked;
    k_work_submit(&apply_work);
}

static void usb_work_cb(struct k_work *work);

static K_WORK_DELAYABLE_DEFINE(usb_work, usb_work_cb);

static void update_usb_hold(void) {
    bool hold = false;

    if (selected_output == ZMK_TRANSPORT_USB) {
        int64_t grace_left = BOOT_GRACE_MS - k_uptime_get();

        if (zmk_usb_is_hid_ready()) {
            hold = true;
        } else if (grace_left > 0 && nrf_power_usbregstatus_vbusdet_get(NRF_POWER)) {
            hold = true;
            k_work_reschedule(&usb_work, K_MSEC(grace_left));
        }
    }
    if (hold != held_for_usb) {
        LOG_DBG("Advertising %s for USB", hold ? "held back" : "released");
        held_for_usb = hold;
        k_work_submit(&apply_work);
    }
}

static void usb_work_cb(struct k_work *work) { update_usb_hold(); }

static int usb_conn_listener(const zmk_event_t *eh) {
    k_work_reschedule(&usb_work, zmk_usb_is_hid_ready() ? K_NO_WAIT : K_MSEC(USB_LOST_DELAY_MS));
    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(klink_adv, usb_conn_listener);
ZMK_SUBSCRIPTION(klink_adv, zmk_usb_conn_state_changed);

int __wrap_zmk_endpoints_select_transport(enum zmk_transport transport) {
    int err = __real_zmk_endpoints_select_transport(transport);
    selected_output = transport;
    update_usb_hold();
    return err;
}

// ZMK's toggle calls its own select directly, which a linker wrap can't see.
int __wrap_zmk_endpoints_toggle_transport(void) {
    int err = __real_zmk_endpoints_toggle_transport();
    selected_output =
        (selected_output == ZMK_TRANSPORT_USB) ? ZMK_TRANSPORT_BLE : ZMK_TRANSPORT_USB;
    update_usb_hold();
    return err;
}

static int load_selected_output(const char *key, size_t len, settings_read_cb read_cb,
                                void *cb_arg, void *param) {
    enum zmk_transport value;

    // An exact match has no remaining key.
    if (settings_name_next(key, NULL) == 0 && len == sizeof(value) &&
        read_cb(cb_arg, &value, sizeof(value)) == sizeof(value)) {
        selected_output = value;
    }
    return 0;
}

// Before main() loads the settings, which is when ZMK starts advertising.
static int klink_adv_init(void) {
    int err = settings_subsys_init();
    if (err == 0) {
        err = settings_load_subtree_direct("endpoints/preferred", load_selected_output, NULL);
    }
    if (err < 0) {
        LOG_ERR("Failed to read the selected output (%d)", err);
    }
    update_usb_hold();
    return 0;
}

SYS_INIT(klink_adv_init, APPLICATION, CONFIG_APPLICATION_INIT_PRIORITY);
