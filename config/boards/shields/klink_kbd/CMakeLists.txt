# Copyright (c) 2025 YANG
# zmk klink indicator
zephyr_library()
zephyr_library_include_directories(${CMAKE_SOURCE_DIR}/include)
zephyr_library_sources(src/klink_indicator.c)

# Default layer behavior (&df), see src/klink_default_layer.c
zephyr_library_sources(src/klink_default_layer.c)
if(CONFIG_ZMK_STUDIO_RPC)
  # Its Studio settings reset hook needs zmk/studio/rpc.h, which includes the
  # Studio protobuf headers ZMK generates into the build root for its app target.
  zephyr_library_include_directories(${CMAKE_BINARY_DIR})
  add_dependencies(${ZEPHYR_CURRENT_LIBRARY} app)
endif()

# Holds back Bluetooth advertising, see src/klink_adv.c
zephyr_library_sources(src/klink_adv.c)
zephyr_ld_options(
  -Wl,--wrap=bt_le_adv_start
  -Wl,--wrap=bt_le_adv_stop
  -Wl,--wrap=zmk_endpoints_select_transport
  -Wl,--wrap=zmk_endpoints_toggle_transport
)

# KBD Lock guard, see src/klink_lock_guard.c
zephyr_library_sources(src/klink_lock_guard.c)
zephyr_ld_options(
  -Wl,--wrap=zmk_pm_soft_off
  -Wl,--wrap=raise_zmk_position_state_changed
  -Wl,--wrap=sys_poweroff
)
