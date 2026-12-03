idf_component_register(SRCS "main.c" "temperature.c" "status_led.c" "load_raw.c" "ads1220.c" "hoist_current.c" "three_phase_vfd.c" "motion_control.c" "motion_port.c" "motion_bench.c" "nrf_receiver.c" "receiver_state.c" "crane_receiver.c" "mcp23017.c"
 INCLUDE_DIRS "." PRIV_REQUIRES esp_driver_gpio esp_driver_i2c esp_driver_spi esp_driver_mcpwm esp_driver_ledc esp_timer esp_rom)
