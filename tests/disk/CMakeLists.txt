if(BUILD_TESTING)
    add_executable(hdd_image_tests
        hdd_image_test.cpp
        ../../src/disk/hdd_image.c
    )
    target_compile_definitions(hdd_image_tests PRIVATE IS_TEST)
    target_include_directories(hdd_image_tests PRIVATE
        ${PROJECT_SOURCE_DIR}/src/include
        ${PROJECT_BINARY_DIR}/src/include
    )
    target_link_libraries(hdd_image_tests PRIVATE GTest::gtest_main minivhd)

    include(GoogleTest)
    gtest_discover_tests(hdd_image_tests)
endif()

if(BUILD_TESTING)
    add_executable(esdi_mcu_reset
        esdi_mcu_reset.c
        ../../src/disk/emu8051/core.c
        ../../src/disk/emu8051/disasm.c
        ../../src/disk/emu8051/opcodes.c
    )
    add_test(NAME EsdiMcu.MovxPage COMMAND esdi_mcu_reset)
    set(ESDI_REV0004_ROM "" CACHE FILEPATH "Local IBM 15F6587 firmware for the ESDI reset trace")
    if(ESDI_REV0004_ROM)
        file(SHA256 "${ESDI_REV0004_ROM}" rom_digest)
        if(NOT rom_digest STREQUAL "ef9a537b6abd13d3dbc9cb9fe71e31c709a915a29563265b204329e6736ac6ec")
            message(FATAL_ERROR "ESDI_REV0004_ROM does not match the archived 15F6587 firmware")
        endif()
        add_test(NAME EsdiMcu.Revision0004Reset COMMAND esdi_mcu_reset "${ESDI_REV0004_ROM}")
        add_test(NAME EsdiMcu.Revision0004AsicTrace COMMAND esdi_mcu_reset "${ESDI_REV0004_ROM}" --trace-asic)
        add_test(NAME EsdiMcu.Revision0004EccPost COMMAND esdi_mcu_reset "${ESDI_REV0004_ROM}" --test-ecc)
        add_test(NAME EsdiMcu.Revision0004BoardPost COMMAND esdi_mcu_reset "${ESDI_REV0004_ROM}" --test-board-post)
        add_test(NAME EsdiMcu.Revision0004ResetMailbox COMMAND esdi_mcu_reset "${ESDI_REV0004_ROM}" --test-reset-mailbox)
        add_test(NAME EsdiMcu.Revision0004DriveConfig COMMAND esdi_mcu_reset "${ESDI_REV0004_ROM}" --test-drive-config)
        add_test(NAME EsdiMcu.Revision0004DriveNoComplete COMMAND esdi_mcu_reset "${ESDI_REV0004_ROM}" --test-drive-no-complete)
    endif()
endif()
