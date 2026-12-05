cmake_minimum_required(VERSION 3.13)

include($ENV{PICO_SDK_PATH}/external/pico_sdk_import.cmake)

set(PROJECT_NAME "pico_sdio_test" C CXX ASM)
project(${PROJECT_NAME})
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

pico_sdk_init()

add_subdirectory(.. pico_sdio)

add_executable(${PROJECT_NAME}
    main.cpp
)

pico_enable_stdio_usb(${PROJECT_NAME} 1)
pico_enable_stdio_uart(${PROJECT_NAME} 0)

target_link_libraries(${PROJECT_NAME}
    pico_sdio
    pico_stdlib
)

target_compile_options(${PROJECT_NAME} PRIVATE -Wall -Wextra)

pico_add_extra_outputs(${PROJECT_NAME})
