cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})

project(firmware)

target_include_directories(app PRIVATE src)

target_sources(app PRIVATE src/main.c
    src/app_control.c
    src/indicators.c
    src/usb_recovery.c
    src/audio/audio_capture.c
    src/audio/audio_encoder.c
    src/audio/audio_pipeline.c
    src/audio/vad.c
    src/audio/voice_segment.c
    src/ble/ble_peripheral.c
    src/ble/audio_sync.c
    src/ble/owner.c
    src/ble/gatt_maintenance.c
    src/ble/gatt_recording.c
    src/ble/gatt_settings.c
    src/ble/gatt_status.c
    src/storage/audio_storage.c)

include(cmake/libfvad.cmake)
