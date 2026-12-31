cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})

project(firmware)

target_include_directories(app PRIVATE src ${ZEPHYR_BASE}/subsys/bluetooth)

target_sources(app PRIVATE src/main.c
    src/app_control.c
    src/device_settings.c
    src/fault_recovery.c
    src/indicators.c
    src/audio/audio_capture.c
    src/audio/audio_encoder.c
    src/audio/audio_pipeline.c
    src/audio/vad.c
    src/audio/voice_segment.c
    src/ble/ble_peripheral.c
    src/ble/audio_sync.c
    src/ble/pairing_button.c
    src/ble/gatt_system.c
    src/ble/gatt_control.c
    src/ble/gatt_recording.c
    src/ble/gatt_settings.c
    src/ble/gatt_sync.c
    src/storage/audio_storage.c)

include(cmake/libfvad.cmake)

option(PROJECTAOX_BENCH_INPUTS "Test input thresholds and segment boundaries" OFF)
if(PROJECTAOX_BENCH_INPUTS)
  if(NOT CONFIG_ASSERT OR PROJECTAOX_BENCH_RECOVERY OR PROJECTAOX_BENCH_MAINTENANCE OR PROJECTAOX_BENCH_STORAGE)
    message(FATAL_ERROR "Input tests require a dedicated debug build")
  endif()
  target_compile_definitions(app PRIVATE PROJECTAOX_BENCH_INPUTS)
  target_sources(app PRIVATE tests/bench_inputs.c)
  set_source_files_properties(src/audio/voice_segment.c PROPERTIES
    COMPILE_DEFINITIONS "vad_process_frame=bench_decision")
endif()

option(PROJECTAOX_BENCH_MAINTENANCE "Use simulated battery for destructive bench tests" OFF)
if(PROJECTAOX_BENCH_MAINTENANCE)
  if(NOT CONFIG_ASSERT OR PROJECTAOX_BENCH_RECOVERY OR PROJECTAOX_BENCH_STORAGE)
    message(FATAL_ERROR "Maintenance simulation requires a dedicated debug build")
  endif()
  target_compile_definitions(app PRIVATE PROJECTAOX_BENCH_MAINTENANCE)
  target_sources(app PRIVATE tests/bench_battery.c)
else()
  target_sources(app PRIVATE src/battery.c)
endif()

option(PROJECTAOX_BENCH_RECOVERY "Inject persistent core startup failure" OFF)
if(PROJECTAOX_BENCH_RECOVERY)
  if(PROJECTAOX_BENCH_STORAGE OR NOT CONFIG_ASSERT)
    message(FATAL_ERROR "Recovery injection requires a dedicated debug build")
  endif()
  target_compile_definitions(app PRIVATE PROJECTAOX_BENCH_RECOVERY)
endif()

option(PROJECTAOX_BENCH_STORAGE "Build the destructive storage bench image" OFF)
if(PROJECTAOX_BENCH_STORAGE)
  target_sources(app PRIVATE tests/bench_storage.c)
  target_compile_definitions(app PRIVATE PROJECTAOX_BENCH_STORAGE)
endif()
