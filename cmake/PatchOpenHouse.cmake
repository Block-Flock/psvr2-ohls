# Copyright 2026, Block-Flock and contributors
# SPDX-License-Identifier: BSL-1.0

# Gets OpenHouse's source ready: cmake -DSOURCE=... -DFLAGS="-mavx -mno-avx2" -P PatchOpenHouse.cmake

# OpenVR's headers, from the commit that OpenHouse has as a submodule.
set(_openvr "https://raw.githubusercontent.com/ValveSoftware/openvr/0924064316de3effbcd1acf1e309182a2deb1c05")
foreach(
	_entry
	"headers/openvr_driver.h=1036efe998d63e82d1d3db2b32a2f58df4a8eeaf5280f50aaf28220ff60a40ab"
	"headers/openvr.h=1e6ed57199896cc1f7c5484e50fa18955e97be15be690beb28d998c877ead7fd"
	"LICENSE=f56ff606104d4ef18e617921a75c73ad73b5a1a1d70c69590c29de16919e04ad"
	)
	string(REPLACE "=" ";" _entry "${_entry}")
	list(GET _entry 0 _name)
	list(GET _entry 1 _hash)
	file(
		DOWNLOAD "${_openvr}/${_name}" "${SOURCE}/third_party/openvr/${_name}"
		TLS_VERIFY ON
		INACTIVITY_TIMEOUT 60
		EXPECTED_HASH "SHA256=${_hash}"
		)
endforeach()

# Set the processor to build for.

set(_file "${SOURCE}/CMakeLists.txt")
file(READ "${_file}" _text)
set(_avx2 "$<$<COMPILE_LANGUAGE:C,CXX>:-mavx2> $<$<COMPILE_LANGUAGE:C,CXX>:-mfma>")
set(_ours "\"$<$<COMPILE_LANGUAGE:C,CXX>:SHELL:${FLAGS}>\"")

string(FIND "${_text}" "${_ours}" _done)
if(NOT _done EQUAL -1)
	return()
endif()
string(FIND "${_text}" "${_avx2}" _found)
if(_found EQUAL -1)
	message(FATAL_ERROR "OpenHouse sets its processor flags differently now, PatchOpenHouse.cmake has to follow")
endif()
string(REPLACE "${_avx2}" "${_ours}" _text "${_text}")
file(WRITE "${_file}" "${_text}")
