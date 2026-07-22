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
