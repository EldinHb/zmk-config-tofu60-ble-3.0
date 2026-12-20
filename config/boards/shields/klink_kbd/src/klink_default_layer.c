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
 * down). N stays on like layer 0 does: when anything else turns it off (&to,
 * &tog, the release of &mo N), it is turned back on. &df 0 goes back to plain
 * layer 0.
 *
 * N is saved at once with settings_save_one(), not through ZMK's 60 s settings
 * debounce, so a KBD Lock or sleep right after the press can't lose it. A press
 * that doesn't change the stored value doesn't write flash. On boot N is
 * restored after settings load; a layer that no longer exists (e.g. removed in
 * ZMK Studio) falls back to 0.
 *
 * The parameter is a layer ID, the same as &to and &tog, so ZMK Studio shows a
 * layer picker and reordering layers doesn't change which layer is meant.
 */

#define DT_DRV_COMPAT zmk_behavior_klink_default_layer

#include <zephyr/device.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/settings/settings.h>
#include <drivers/behavior.h>

#include <zmk/behavior.h>
#include <zmk/event_manager.h>
#include <zmk/events/layer_state_changed.h>
#include <zmk/keymap.h>

LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

#if DT_HAS_COMPAT_STATUS_OKAY(DT_DRV_COMPAT)

#define SETTINGS_SUBTREE "klink"
#define SETTINGS_NAME "default_layer"

// Only touched from the system work queue (behaviors, the restore and the
// reassert work), apart from the settings load in main() before that starts.
static zmk_keymap_layer_id_t default_layer; // ZMK's default layer (0) = nothing extra
static zmk_keymap_layer_id_t stored_layer;  // value in flash; absent counts as 0

static bool is_base(zmk_keymap_layer_id_t layer) { return layer == zmk_keymap_layer_default(); }

// A layer ID is valid if the keymap currently has a layer with that ID. With
// ZMK Studio, IDs of removed or not yet added layers have no index.
static bool layer_exists(zmk_keymap_layer_id_t layer) {
    if (layer >= ZMK_KEYMAP_LAYERS_LEN) {
        return false;
    }
    for (zmk_keymap_layer_index_t i = 0; i < ZMK_KEYMAP_LAYERS_LEN; i++) {
        if (zmk_keymap_layer_index_to_id(i) == layer) {
            return true;
        }
    }
    return false;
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
static void save(zmk_keymap_layer_id_t layer) {
    if (layer == stored_layer) {
        return;
    }
    int err = settings_save_one(SETTINGS_SUBTREE "/" SETTINGS_NAME, &layer, sizeof(layer));
    if (err < 0) {
        // The layer is still applied, it just won't survive a reset.
        LOG_ERR("Default layer: failed to save layer %d (%d)", layer, err);
        return;
    }
    stored_layer = layer;
}
#else
static void save(zmk_keymap_layer_id_t layer) {}
#endif

static int df_binding_pressed(struct zmk_behavior_binding *binding,
                              struct zmk_behavior_binding_event event) {
    zmk_keymap_layer_id_t layer = binding->param1;

    if (!is_base(layer) && !layer_exists(layer)) {
        LOG_WRN("Default layer: layer %d doesn't exist", layer);
        return -EINVAL;
    }

    LOG_INF("Default layer: %d", layer);
    apply(layer);
    save(layer);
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

// Keep the default layer on. Deferred to the work queue so the rest of the
// listeners see the turn-off event before the turn-on event, in order.
static void reassert_work_cb(struct k_work *work) {
    if (!is_base(default_layer) && !zmk_keymap_layer_active(default_layer)) {
        LOG_DBG("Default layer: turning layer %d back on", default_layer);
        zmk_keymap_layer_activate(default_layer);
    }
}

static K_WORK_DEFINE(reassert_work, reassert_work_cb);

static int layer_state_listener(const zmk_event_t *eh) {
    const struct zmk_layer_state_changed *ev = as_zmk_layer_state_changed(eh);

    if (ev != NULL && !ev->state && ev->layer == default_layer && !is_base(default_layer)) {
        k_work_submit(&reassert_work);
    }
    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(klink_default_layer, layer_state_listener);
ZMK_SUBSCRIPTION(klink_default_layer, zmk_layer_state_changed);

#if IS_ENABLED(CONFIG_SETTINGS)

static void restore_work_cb(struct k_work *work) {
    zmk_keymap_layer_id_t layer = stored_layer;

    if (!is_base(layer) && !layer_exists(layer)) {
        LOG_WRN("Default layer: saved layer %d doesn't exist, using layer 0", layer);
        layer = zmk_keymap_layer_default();
    }
    LOG_INF("Default layer: restored %d", layer);
    apply(layer);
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

#endif // DT_HAS_COMPAT_STATUS_OKAY(DT_DRV_COMPAT)
