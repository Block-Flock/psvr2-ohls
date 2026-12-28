# Copyright 2026, Mehrab Kooner
# SPDX-License-Identifier: BSL-1.0

# Shows dots in the headset and fits the gaze to the user's eyes. Talks to whichever OpenXR runtime is active.
add_executable(psvr2-eye-calibration eye_calibration.cpp ec_fit.hpp ec_gpu.hpp)
target_link_libraries(
	psvr2-eye-calibration
	PRIVATE
		drv_includes
		aux_math
		aux_util
		xrt-external-openxr
		xrt-external-cjson
		Vulkan::Vulkan
		Threads::Threads
		${CMAKE_DL_LIBS}
	)
# OpenXR structs are set up from their type alone, which leaves the rest zero.
target_compile_options(psvr2-eye-calibration PRIVATE -Wno-missing-field-initializers)
install(TARGETS psvr2-eye-calibration RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
