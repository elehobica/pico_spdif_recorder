if (NOT TARGET pico_fatfs_customized)
    # pico_fatfs_for_custom (disk I/O by SPI) and pico_fatfs_sdio (SDIO) of pico_fatfs, without its FatFs
    add_subdirectory(pico_fatfs pico_fatfs)

    add_library(pico_fatfs_customized INTERFACE)

    set(FATFS_REV R0.16)

    target_sources(pico_fatfs_customized INTERFACE
        ${CMAKE_CURRENT_LIST_DIR}/pico_fatfs/fatfs/ffunicode.c  # original
        ${CMAKE_CURRENT_LIST_DIR}/${FATFS_REV}/ff.c             # customized for timezone
        ${CMAKE_CURRENT_LIST_DIR}/${FATFS_REV}/ffsystem.c       # customized for reentrant
        ${CMAKE_CURRENT_LIST_DIR}/tf_card_override.c            # overridden for fattime and timezone
    )

    # ffconf.h of ${FATFS_REV} (not pico_fatfs/fatfs/conf), ff.h and diskio.h of pico_fatfs/fatfs
    target_include_directories(pico_fatfs_customized INTERFACE
        ${CMAKE_CURRENT_LIST_DIR}
        ${CMAKE_CURRENT_LIST_DIR}/${FATFS_REV}
        ${CMAKE_CURRENT_LIST_DIR}/pico_fatfs/fatfs
    )

    target_link_libraries(pico_fatfs_customized INTERFACE
        pico_aon_timer
        pico_stdlib
        pico_fatfs_for_custom
        pico_fatfs_sdio
    )
endif()
