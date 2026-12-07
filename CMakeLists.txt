cmake_minimum_required(VERSION 3.13)

# define "w" board to use cyw43_arch_xxx() function
if(PICO_BOARD)
    unset(PICO_BOARD)
endif()
if(PICO_PLATFORM STREQUAL rp2350)
    set(PICO_BOARD pico2_w)
else()
    set(PICO_BOARD pico_w)
endif()

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

include($ENV{PICO_SDK_PATH}/external/pico_sdk_import.cmake)
include($ENV{PICO_EXTRAS_PATH}/external/pico_extras_import.cmake)

set(project_name "pico_spdif_recorder" C CXX ASM)
project(${project_name})
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

pico_sdk_init()

add_subdirectory(lib/pico_spdif_rx pico_spdif_rx)
add_subdirectory(lib/pico_audio_i2s_32b/src/pico_audio_32b pico_audio_32b)
add_subdirectory(lib/pico_fatfs_customized pico_fatfs_customized)
add_subdirectory(lib/pico_ntp_client pico_ntp_client)
add_subdirectory(lib/pico_flash_param pico_flash_param)
add_subdirectory(lib/pico_flash_param/samples/lib/picow_config_wifi picow_config_wifi)

add_executable(${PROJECT_NAME}
    src/main.cpp
    src/spdif_rec_wav.cpp
    src/wav_file_status.cpp
    src/wav_file_cmd.cpp
    src/wav_file.cpp
    src/rec_folder.cpp
)

target_include_directories(${PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}
    $ENV{PICO_EXAMPLES_PATH}/pico_w/wifi/
)

target_link_libraries(${PROJECT_NAME}
    hardware_adc
    pico_aon_timer
    pico_fatfs_customized
    pico_flash_param
    pico_multicore
    pico_ntp_client
    pico_spdif_rx
    pico_stdlib
    picow_config_wifi
)

# periodic f_sync interval in MB to write FAT chain gradually (default: 64 in wav_file.h, 0: disabled)
if(DEFINED PERIODIC_SYNC_MBYTES)
    message(STATUS "PERIODIC_SYNC_MBYTES=${PERIODIC_SYNC_MBYTES}")
    target_compile_definitions(${PROJECT_NAME} PRIVATE PERIODIC_SYNC_MBYTES=${PERIODIC_SYNC_MBYTES}u)
endif()

# debug build: adds test commands (e.g. preset of a large file) to the serial interface, not for release
# (compiler optimization is the same as release: independent of CMAKE_BUILD_TYPE)
option(DEBUG_BUILD "Build with test commands" OFF)
if(DEBUG_BUILD)
    message(STATUS "DEBUG_BUILD=ON")
    target_compile_definitions(${PROJECT_NAME} PRIVATE DEBUG_BUILD=1)
endif()

# DMA channels 2 and 3 are used by pico_spdif_rx (see _spdif_rx_init() in main.cpp), which claims them
# only while running: keep pico_sdio away from them
target_compile_definitions(${PROJECT_NAME} PRIVATE SDIO_DMA_CH_EXCLUDE_MASK=0x0cu)
# RAM is nearly full (the heap must hold the queues of spdif_rec_wav): the staging buffer of
# sdio_diskio is used only for buffers not aligned to 4 bytes, which the recorder never passes
# (WAV data is written from aligned buffers at file positions of multiples of 4), so keep it 1 block
target_compile_definitions(${PROJECT_NAME} PRIVATE SDIO_DISKIO_STAGE_BLOCKS=1)

pico_enable_stdio_usb(${PROJECT_NAME} 1)
pico_enable_stdio_uart(${PROJECT_NAME} 0)

pico_add_extra_outputs(${PROJECT_NAME}) # create map/bin/hex/uf2 files
