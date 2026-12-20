/*
 * Default layer behavior (&df N): makes layer N the base layer and keeps it
 * across sleep, KBD Lock and power cycles.
 *
 * ZMK keeps layer state in RAM only. Deep sleep and KBD Lock are nRF52 System
 * OFF, which ends in a reset, so a layer picked with &to or &tog is gone after
 * wake. That breaks a per-OS base layer (Windows/macOS).
 *
 * ZMK's own default layer is fixed at layer 0, so N is a normal layer kept
 * active on top of it: momentary layers still work, but only the ones placed
 * above N in the layer list (ZMK resolves keys from the highest active layer
 * down to layer 0, and ignores layers listed below layer 0). N must therefore
 * be listed above layer 0; a press of &df with a layer that isn't is ignored.
 * N stays on like layer 0 does: when anything else turns it off (&to, &tog,
 * the release of &mo N), it is turned back on at once, before the next key
 * event. &df 0 goes back to plain layer 0.
 *
 * N is saved at once with settings_save_one(), not through ZMK's settings
 * debounce, so a KBD Lock or sleep right after the press can't lose it. A press
 * that doesn't change the stored value doesn't write flash. On boot N is
 * restored after settings load.
 *
 * The parameter is a layer ID, the same as &to and &tog, so ZMK Studio shows a
 * layer picker and reordering layers doesn't change which layer is meant. ZMK
 * reuses the ID of a removed layer for the next added one, and Studio's
 * "restore stock settings" can give an ID back to a different layer, so a
 * saved ID must not outlive its layer:
 * - Studio's settings reset clears the saved layer and turns it off.
 * - After any Studio change (remove, move, ...) and at boot, a layer that no
 *   longer exists or is no longer listed above layer 0 is turned off and the
 *   saved value is set back to 0. Studio changes count before Save, so a
 *   removal that is later discarded still clears the selection.
 */

#define DT_DRV_COMPAT zmk_behavior_klink_default_layer

#include <zephyr/device.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/settings/settings.h>
#include <zephyr/sys/atomic.h>
#include <drivers/behavior.h>

#include <zmk/behavior.h>
#include <zmk/event_manager.h>
#include <zmk/events/layer_state_changed.h>
#include <zmk/keymap.h>

#if IS_ENABLED(CONFIG_ZMK_STUDIO_RPC)
#include <zmk/studio/rpc.h>
#endif

LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

#if DT_HAS_COMPAT_STATUS_OKAY(DT_DRV_COMPAT)

#define SETTINGS_SUBTREE "klink"
#define SETTINGS_NAME "default_layer"
#define SETTINGS_KEY SETTINGS_SUBTREE "/" SETTINGS_NAME

// Changed only on the system work queue (behaviors and the work items below),
// apart from the settings load in main() before any of that runs.
static zmk_keymap_layer_id_t default_layer; // ZMK's default layer (0) = nothing extra
static zmk_keymap_layer_id_t stored_layer;  // value in flash; absent counts as 0

static bool is_base(zmk_keymap_layer_id_t layer) { return layer == zmk_keymap_layer_default(); }

// Current position of a layer ID in the layer list, or -1 if the keymap has no
// layer with that ID (with ZMK Studio: removed or not yet added).
static int layer_index(zmk_keymap_layer_id_t layer) {
    if (layer >= ZMK_KEYMAP_LAYERS_LEN) {
        return -1;
    }
    for (zmk_keymap_layer_index_t i = 0; i < ZMK_KEYMAP_LAYERS_LEN; i++) {
        if (zmk_keymap_layer_index_to_id(i) == layer) {
            return i;
        }
    }
    return -1;
}

// Why a layer can't be the default layer, or NULL if it can. ZMK only looks at
// layers listed above its default layer, so one at or below it would be active
// but never used.
static const char *unusable_reason(zmk_keymap_layer_id_t layer) {
    int index = layer_index(layer);

    if (index < 0) {
        return "doesn't exist";
    }
    if (index <= layer_index(zmk_keymap_layer_default())) {
        return "isn't listed above layer 0";
    }
    return NULL;
}

static void apply(zmk_keymap_layer_id_t layer) {
    zmk_keymap_layer_id_t old = default_layer;

    // Set first, so turning off the old layer isn't seen as something to undo.
    default_layer = layer;

    if (!is_base(old) && old != layer) {
        zmk_keymap_layer_deactivate(old);
    }
    if (!is_base(layer)) {
        zmk_keymap_layer_activate(layer);
    }
}

#if IS_ENABLED(CONFIG_SETTINGS)
static int persist(zmk_keymap_layer_id_t layer) {
    if (layer == stored_layer) {
        return 0;
    }
    // Layer 0 is stored as no value, the same as a keyboard that never had one.
    int err = is_base(layer) ? settings_delete(SETTINGS_KEY)
                             : settings_save_one(SETTINGS_KEY, &layer, sizeof(layer));
    if (err < 0) {
        // The layer is still applied, it just won't survive a reset.
        LOG_ERR("Default layer: failed to save layer %d (%d)", layer, err);
        return err;
    }
    stored_layer = layer;
    return 0;
}
#else
static int persist(zmk_keymap_layer_id_t layer) { return 0; }
#endif

static void select_layer(zmk_keymap_layer_id_t layer) {
    apply(layer);
    persist(layer);
}

static int df_binding_pressed(struct zmk_behavior_binding *binding,
                              struct zmk_behavior_binding_event event) {
    zmk_keymap_layer_id_t layer = binding->param1;

    if (!is_base(layer)) {
        const char *reason = unusable_reason(layer);
        if (reason != NULL) {
            LOG_WRN("Default layer: ignoring layer %d, it %s", layer, reason);
            return ZMK_BEHAVIOR_OPAQUE;
        }
    }

    LOG_INF("Default layer: %d", layer);
    select_layer(layer);
    return ZMK_BEHAVIOR_OPAQUE;
}

static int df_binding_released(struct zmk_behavior_binding *binding,
                               struct zmk_behavior_binding_event event) {
    return ZMK_BEHAVIOR_OPAQUE;
}

#if IS_ENABLED(CONFIG_ZMK_BEHAVIOR_METADATA)

static const struct behavior_parameter_value_metadata param_values[] = {
    {
        .display_name = "Layer",
        .type = BEHAVIOR_PARAMETER_VALUE_TYPE_LAYER_ID,
    },
};

static const struct behavior_parameter_metadata_set param_metadata_set[] = {{
    .param1_values = param_values,
    .param1_values_len = ARRAY_SIZE(param_values),
}};

static const struct behavior_parameter_metadata metadata = {
    .sets_len = ARRAY_SIZE(param_metadata_set),
    .sets = param_metadata_set,
};

#endif // IS_ENABLED(CONFIG_ZMK_BEHAVIOR_METADATA)

static const struct behavior_driver_api df_driver_api = {
    .binding_pressed = df_binding_pressed,
    .binding_released = df_binding_released,
#if IS_ENABLED(CONFIG_ZMK_BEHAVIOR_METADATA)
    .parameter_metadata = &metadata,
#endif
};

BEHAVIOR_DT_INST_DEFINE(0, NULL, NULL, NULL, NULL, POST_KERNEL, CONFIG_KERNEL_INIT_PRIORITY_DEFAULT,
                        &df_driver_api);

// Keep the default layer on. This runs synchronously inside the layer change
// that turned it off, so the next key event in the same batch (several are
// processed in one work item) already sees it on again. The turn-on raises a
// nested event, hence the guard. This is the only zmk_layer_state_changed
// listener in this firmware (see the linker map), so no other listener sees
// the events out of order.
static bool reasserting;

static int layer_state_listener(const zmk_event_t *eh) {
    const struct zmk_layer_state_changed *ev = as_zmk_layer_state_changed(eh);

    if (ev == NULL || ev->state || reasserting || ev->layer != default_layer ||
        is_base(default_layer)) {
        return ZMK_EV_EVENT_BUBBLE;
    }

    LOG_DBG("Default layer: turning layer %d back on", default_layer);
    reasserting = true;
    zmk_keymap_layer_activate(default_layer);
    reasserting = false;
    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(klink_default_layer, layer_state_listener);
ZMK_SUBSCRIPTION(klink_default_layer, zmk_layer_state_changed);

#if IS_ENABLED(CONFIG_SETTINGS)

static void restore_work_cb(struct k_work *work) {
    zmk_keymap_layer_id_t layer = stored_layer;

    if (!is_base(layer)) {
        const char *reason = unusable_reason(layer);
        if (reason != NULL) {
            // Saved as 0 too: ZMK reuses removed IDs, so the saved ID could
            // later point at a new layer.
            LOG_WRN("Default layer: saved layer %d %s, using layer 0", layer, reason);
            layer = zmk_keymap_layer_default();
        }
    }
    LOG_INF("Default layer: restored %d", layer);
    select_layer(layer);
}

static K_WORK_DEFINE(restore_work, restore_work_cb);

static int df_settings_set(const char *name, size_t len, settings_read_cb read_cb, void *cb_arg) {
    const char *next;

    if (!settings_name_steq(name, SETTINGS_NAME, &next) || next) {
        return -ENOENT;
    }
    if (len != sizeof(stored_layer)) {
        LOG_WRN("Default layer: ignoring saved value of size %d", len);
        return -EINVAL;
    }

    zmk_keymap_layer_id_t layer;
    int ret = read_cb(cb_arg, &layer, sizeof(layer));
    if (ret <= 0) {
        LOG_ERR("Default layer: failed to read saved value (%d)", ret);
        return ret < 0 ? ret : -EIO;
    }
    stored_layer = layer;
    return 0;
}

// Runs after every setting has been read, so the keymap's layer order loaded
// from ZMK Studio is known. Layer changes raise events: do it on the work
// queue like any key press, not on the main thread.
static int df_settings_commit(void) {
    k_work_submit(&restore_work);
    return 0;
}

SETTINGS_STATIC_HANDLER_DEFINE(klink_default_layer, SETTINGS_SUBTREE, NULL, df_settings_set,
                               df_settings_commit, NULL);

#endif // IS_ENABLED(CONFIG_SETTINGS)

#if IS_ENABLED(CONFIG_ZMK_STUDIO_RPC)

// Studio RPCs run on their own thread; layer state and flash are changed on
// the system work queue like everywhere else in this file.

// Layer ID + 1 of a selection to drop, 0 for none.
static atomic_t drop_request;

// Drop the selection, also from flash: ZMK reuses removed IDs, so the saved ID
// could later point at a new layer. Done even if the ID is valid again by now
// (removed, then reused by an added layer): it's no longer the chosen layer.
static void drop_work_cb(struct k_work *work) {
    atomic_val_t request = atomic_clear(&drop_request);

    if (request != 0 && default_layer == (zmk_keymap_layer_id_t)(request - 1)) {
        select_layer(zmk_keymap_layer_default());
    }
}

static K_WORK_DEFINE(drop_work, drop_work_cb);

// ZMK raises no event when Studio removes or moves a layer, but every keymap
// change made through Studio raises an RPC notification, on the RPC thread
// right after the change (before Save). Check at once on each one rather than
// in the work item: queued work coalesces, so a quick remove and add could
// otherwise look like nothing happened.
static int studio_notification_listener(const zmk_event_t *eh) {
    zmk_keymap_layer_id_t layer = default_layer;

    if (is_base(layer)) {
        return ZMK_EV_EVENT_BUBBLE;
    }
    const char *reason = unusable_reason(layer);
    if (reason != NULL) {
        LOG_WRN("Default layer: layer %d %s, using layer 0", layer, reason);
        atomic_set(&drop_request, layer + 1);
        k_work_submit(&drop_work);
    }
    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(klink_default_layer_studio, studio_notification_listener);
ZMK_SUBSCRIPTION(klink_default_layer_studio, zmk_studio_rpc_notification);

#define RESET_TIMEOUT K_SECONDS(2)

static K_SEM_DEFINE(reset_done, 0, 1);
static int reset_result;

static void reset_work_cb(struct k_work *work) {
    apply(zmk_keymap_layer_default());
    reset_result = settings_delete(SETTINGS_KEY);
    if (reset_result == 0) {
        stored_layer = zmk_keymap_layer_default();
    }
    k_sem_give(&reset_done);
}

static K_WORK_DEFINE(reset_work, reset_work_cb);

// Studio's "restore stock settings": the stock keymap may give the saved ID to
// another layer (or none), so forget the selection.
static int df_studio_settings_reset(void) {
    k_sem_reset(&reset_done);
    k_work_submit(&reset_work);
    if (k_sem_take(&reset_done, RESET_TIMEOUT) != 0) {
        LOG_ERR("Default layer: timed out clearing the saved layer");
        return -ETIMEDOUT;
    }
    if (reset_result < 0) {
        LOG_ERR("Default layer: failed to clear the saved layer (%d)", reset_result);
    }
    return reset_result;
}

ZMK_RPC_SUBSYSTEM_SETTINGS_RESET(klink_default_layer, df_studio_settings_reset);

#endif // IS_ENABLED(CONFIG_ZMK_STUDIO_RPC)

#endif // DT_HAS_COMPAT_STATUS_OKAY(DT_DRV_COMPAT)
