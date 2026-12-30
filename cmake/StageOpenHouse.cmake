# Copyright 2026, Block-Flock and contributors
# SPDX-License-Identifier: BSL-1.0

# Puts what was built of OpenHouse into one folder, laid out like its releases.

file(REMOVE_RECURSE "${OUT}")
file(MAKE_DIRECTORY "${OUT}/apps" "${OUT}/lh-licenses")
file(COPY "${BINARY}/openvr/lighthouse/bin/linux64/driver_lighthouse.so" DESTINATION "${OUT}")

# The ones with a window are only built if GLFW 3.4, OpenGL and FreeType are there.
foreach(
	_app
	lhtool
	lhcapture
	lhviz
	lhsession
	openhouse-viewer
	openhouse-overlay
	doorman-dongle-manager
	openhouse-updater
	openhouse-basestations
	openhouse-headpose
	)
	if(EXISTS "${BINARY}/${_app}")
		file(COPY "${BINARY}/${_app}" DESTINATION "${OUT}/apps")
	endif()
endforeach()

file(READ "${BINARY}/VERSION.txt" _version)
string(STRIP "${_version}" _version)
file(WRITE "${OUT}/VERSION.txt" "${_version} ${CPU}\n")
configure_file("${SOURCE}/LICENSE" "${OUT}/LICENSE.txt" COPYONLY)
configure_file("${SOURCE}/third_party/hidapi/LICENSE-bsd.txt" "${OUT}/lh-licenses/hidapi.txt" COPYONLY)
configure_file("${SOURCE}/third_party/imgui/LICENSE.txt" "${OUT}/lh-licenses/imgui.txt" COPYONLY)
configure_file("${SOURCE}/third_party/openvr/LICENSE" "${OUT}/lh-licenses/openvr.txt" COPYONLY)
file(COPY "${SOURCE}/third_party/fusion-pixel/licenses/" DESTINATION "${OUT}/lh-licenses/fusion-pixel")
