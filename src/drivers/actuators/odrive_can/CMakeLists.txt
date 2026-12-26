############################################################################
#
#   Copyright (c) 2026 PX4 Development Team. All rights reserved.
#
############################################################################

px4_add_module(
	MODULE drivers__actuators__odrive_can
	MAIN odrive_can
	SRCS
		ODriveCAN.cpp
		ODriveCAN.hpp
		CANSimple.hpp
	MODULE_CONFIG
		module.yaml
	DEPENDS
		mixer_module
)

px4_add_unit_gtest(SRC CANSimpleTest.cpp)

if(PX4_BOARD_LABEL STREQUAL "balance" OR PX4_BOARD_LABEL STREQUAL "ron")
    set(ron_extra_flags)
    if(PX4_BOARD_LABEL STREQUAL "ron")
        target_compile_definitions(drivers__actuators__odrive_can PRIVATE RON_UNIFIED)
        set(ron_extra_flags --cfg ron_hil)
        target_sources(drivers__actuators__odrive_can PRIVATE DriveIO.cpp)
    else()
        target_sources(drivers__actuators__odrive_can PRIVATE LegacyBalance.cpp)
    endif()
    find_program(RON_RUSTC rustc REQUIRED)
    set(balance_object ${CMAKE_CURRENT_BINARY_DIR}/ron_balance.o)
    add_custom_command(OUTPUT ${balance_object}
        COMMAND ${RON_RUSTC} --edition 2024 --crate-type lib --emit obj ${ron_extra_flags}
            --target thumbv7em-none-eabihf -C target-cpu=cortex-m7
            -C panic=abort -C opt-level=3 -D warnings
            ${CMAKE_CURRENT_SOURCE_DIR}/balance.rs -o ${balance_object}
        DEPENDS balance.rs mixer.rs bench.rs hil.rs odometry.rs VERBATIM)
    set_source_files_properties(${balance_object} PROPERTIES EXTERNAL_OBJECT TRUE GENERATED TRUE)
    target_sources(drivers__actuators__odrive_can PRIVATE Balance.cpp)
    if(PX4_BOARD_LABEL STREQUAL "balance")
        target_sources(drivers__actuators__odrive_can PRIVATE ${balance_object})
    endif()
    target_compile_definitions(drivers__actuators__odrive_can PRIVATE RON_BALANCE)
endif()

if(PX4_BOARD_LABEL STREQUAL "ron")
    px4_add_module(
        MODULE modules__ron_controller
        MAIN ron_controller
        SRCS Controller.cpp ${balance_object}
    )
    target_compile_definitions(modules__ron_controller PRIVATE RON_BALANCE)
    px4_add_module(
        MODULE modules__ron_estimator
        MAIN ron_estimator
        SRCS Estimator.cpp
    )
    px4_add_module(
        MODULE modules__ron_mixer
        MAIN ron_mixer
        SRCS Mixer.cpp
    )
endif()
