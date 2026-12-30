# Copyright 2026, Block-Flock and contributors
# SPDX-License-Identifier: BSL-1.0

# Builds OpenHouse (https://github.com/YusufOzmen01/openhouse, MIT) along with Monado, for the processor of this PC, and
# installs it in share/openhouse, so that lighthouse devices work without setting OPENHOUSE_PATH.
#
# It is the commit that psvr2-ohls is used with, which is newer than OpenHouse's last release. If a package that it needs
# is missing, a ready-made build of the same commit is used instead, see BundleOpenHouse.cmake.

set(XRT_OPENHOUSE_COMMIT "e349aa7446c07c3538ee819d1a788c5980f0e9f8")

# OpenHouse always asks for AVX2 and FMA. Its driver then crashes on a processor without them.
set(XRT_OPENHOUSE_CPU
    "auto"
    CACHE STRING "Processor to build OpenHouse for: auto (this PC's), avx2, avx or sse4"
	)
set_property(CACHE XRT_OPENHOUSE_CPU PROPERTY STRINGS auto avx2 avx sse4)

set(_openhouse_cpu "${XRT_OPENHOUSE_CPU}")
if(_openhouse_cpu STREQUAL "auto")
	set(_openhouse_cpuinfo "")
	if(EXISTS "/proc/cpuinfo")
		file(STRINGS "/proc/cpuinfo" _openhouse_cpuinfo REGEX "^flags" LIMIT_COUNT 1)
	endif()
	set(_openhouse_cpuinfo "${_openhouse_cpuinfo} ")
	if(_openhouse_cpuinfo MATCHES " avx2 " AND _openhouse_cpuinfo MATCHES " fma ")
		set(_openhouse_cpu "avx2")
	elseif(_openhouse_cpuinfo MATCHES " avx ")
		set(_openhouse_cpu "avx")
	else()
		set(_openhouse_cpu "sse4")
	endif()
endif()
if(_openhouse_cpu STREQUAL "avx2")
	set(_openhouse_flags "-mavx2 -mfma")
elseif(_openhouse_cpu STREQUAL "avx")
	set(_openhouse_flags "-mavx -mno-avx2 -mno-fma")
elseif(_openhouse_cpu STREQUAL "sse4")
	set(_openhouse_flags "-msse4.2 -mno-avx")
else()
	message(FATAL_ERROR "XRT_OPENHOUSE_CPU is '${XRT_OPENHOUSE_CPU}', it has to be auto, avx2, avx or sse4")
endif()

# Look for its packages in a project of its own, so that nothing they define ends up in Monado's build.
set(_openhouse_check "${CMAKE_BINARY_DIR}/openhouse-check")
file(
	WRITE "${_openhouse_check}/CMakeLists.txt"
	"cmake_minimum_required(VERSION 3.20)
project(openhouse_check LANGUAGES C CXX)
find_package(Eigen3 REQUIRED NO_MODULE)
find_package(Ceres REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(ZLIB REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(UDEV REQUIRED libudev)
# Only for its apps with a window
pkg_check_modules(GLFW glfw3>=3.4)
find_package(OpenGL)
find_package(Freetype)
if(GLFW_FOUND AND OpenGL_FOUND AND Freetype_FOUND)
	message(STATUS \"openhouse apps: yes\")
endif()
"
	)
file(REMOVE_RECURSE "${_openhouse_check}/build")
execute_process(
	COMMAND
		"${CMAKE_COMMAND}" -S "${_openhouse_check}" -B "${_openhouse_check}/build" -G "${CMAKE_GENERATOR}"
		"-DCMAKE_MAKE_PROGRAM=${CMAKE_MAKE_PROGRAM}" "-DCMAKE_C_COMPILER=${CMAKE_C_COMPILER}"
		"-DCMAKE_CXX_COMPILER=${CMAKE_CXX_COMPILER}" "-DCMAKE_PREFIX_PATH=${CMAKE_PREFIX_PATH}"
	RESULT_VARIABLE _openhouse_check_result
	OUTPUT_VARIABLE _openhouse_check_log
	ERROR_VARIABLE _openhouse_check_log
	)
if(NOT _openhouse_check_result EQUAL 0)
	string(REGEX MATCH "CMake Error[^\n]*\n[^\n]*\n?[^\n]*\n?[^\n]*" _openhouse_check_error "${_openhouse_check_log}")
	message(
		WARNING "A package that OpenHouse needs is missing, so a ready-made build of it is used, which is slower on "
			"processors with AVX2. The packages are in doc/setup_linux.md.\n${_openhouse_check_error}"
		)
	include(BundleOpenHouse)
	return()
endif()

message(STATUS "OpenHouse will be built for ${_openhouse_cpu}")
if(_openhouse_check_log MATCHES "openhouse apps: yes")
	set(_openhouse_apps ON)
else()
	set(_openhouse_apps OFF)
	message(STATUS "Without its apps that have a window, they need GLFW 3.4, OpenGL and FreeType")
endif()

# Monado compiles at the same time, so leave it some of the processor and the memory.
include(ProcessorCount)
processorcount(_openhouse_jobs)
math(EXPR _openhouse_jobs "(${_openhouse_jobs} + 1) / 2")
if(_openhouse_jobs LESS 1)
	set(_openhouse_jobs 1)
endif()

set(XRT_OPENHOUSE_INSTALL_DIR "${CMAKE_INSTALL_FULL_DATADIR}/openhouse")
set(_openhouse_prefix "${CMAKE_BINARY_DIR}/openhouse")
set(_openhouse_stage "${_openhouse_prefix}/package")

# An empty GIT_SUBMODULES means none.
cmake_policy(SET CMP0097 NEW)

include(ExternalProject)
ExternalProject_Add(
	openhouse
	PREFIX "${_openhouse_prefix}"
	GIT_REPOSITORY "https://github.com/YusufOzmen01/openhouse.git"
	GIT_TAG "${XRT_OPENHOUSE_COMMIT}"
	# Its only submodule is OpenVR, which is big. PatchOpenHouse.cmake gets the few files that are needed.
	GIT_SUBMODULES ""
	UPDATE_DISCONNECTED ON
	PATCH_COMMAND "${CMAKE_COMMAND}" "-DSOURCE=<SOURCE_DIR>" "-DFLAGS=${_openhouse_flags}" -P
		      "${CMAKE_CURRENT_LIST_DIR}/PatchOpenHouse.cmake"
	CMAKE_ARGS "-DCMAKE_BUILD_TYPE=Release"
		   "-DCMAKE_C_COMPILER=${CMAKE_C_COMPILER}"
		   "-DCMAKE_CXX_COMPILER=${CMAKE_CXX_COMPILER}"
		   "-DCMAKE_PREFIX_PATH=${CMAKE_PREFIX_PATH}"
		   "-DLH_BUILD_VIEWER=${_openhouse_apps}"
		   "-DLH_BUILD_TESTS=OFF"
		   "-DLH_BUILD_ORACLE_TESTS=OFF"
	BUILD_COMMAND "${CMAKE_COMMAND}" --build <BINARY_DIR> --parallel ${_openhouse_jobs}
	INSTALL_COMMAND "${CMAKE_COMMAND}" "-DSOURCE=<SOURCE_DIR>" "-DBINARY=<BINARY_DIR>" "-DOUT=${_openhouse_stage}"
			"-DCPU=${_openhouse_cpu}" -P "${CMAKE_CURRENT_LIST_DIR}/StageOpenHouse.cmake"
	LIST_SEPARATOR "|"
	)

install(
	DIRECTORY "${_openhouse_stage}/"
	DESTINATION "${XRT_OPENHOUSE_INSTALL_DIR}"
	USE_SOURCE_PERMISSIONS
	)
