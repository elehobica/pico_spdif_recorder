cmake_minimum_required(VERSION 3.13)

include($ENV{PICO_SDK_PATH}/external/pico_sdk_import.cmake)

set(PROJECT_NAME "pico_sdio_test" C CXX ASM)
project(${PROJECT_NAME})
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

pico_sdk_init()

add_subdirectory(.. pico_sdio)

# FatFs and its configuration of pico_fatfs (same as pico_fatfs benchmark), with disk I/O by pico_sdio
set(FATFS_DIR ${CMAKE_CURRENT_LIST_DIR}/../../pico_fatfs_customized/pico_fatfs/fatfs)
add_library(test_fatfs INTERFACE)
target_sources(test_fatfs INTERFACE
    ${FATFS_DIR}/ff.c
    ${FATFS_DIR}/ffsystem.c
    ${FATFS_DIR}/ffunicode.c
)
target_include_directories(test_fatfs INTERFACE
    ${FATFS_DIR}
    ${FATFS_DIR}/conf
)

add_executable(${PROJECT_NAME}
    main.cpp
    fatfs_bench.cpp
)

pico_enable_stdio_usb(${PROJECT_NAME} 1)
pico_enable_stdio_uart(${PROJECT_NAME} 0)

target_link_libraries(${PROJECT_NAME}
    pico_sdio
    pico_sdio_diskio
    test_fatfs
    pico_stdlib
)

target_compile_options(${PROJECT_NAME} PRIVATE -Wall -Wextra)
target_compile_definitions(${PROJECT_NAME} PRIVATE SDIO_DISKIO_AS_DEFAULT)

pico_add_extra_outputs(${PROJECT_NAME})
