# Copyright 2026, Block-Flock and contributors
# SPDX-License-Identifier: BSL-1.0

# Gets a release of OpenHouse (https://github.com/YusufOzmen01/openhouse, MIT) from its own release page, checks it, and
# installs it next to Monado, so that lighthouse devices work without setting OPENHOUSE_PATH.
#
# To use another release: change the version and the hash, which the release page lists.

set(XRT_OPENHOUSE_VERSION "1.0.5")
set(XRT_OPENHOUSE_SHA256 "9927ce48099dce1e96044d117672b3725e8401286bd91ba51ecb8163a430974a")
set(XRT_OPENHOUSE_URL
    "https://github.com/YusufOzmen01/openhouse/releases/download/v${XRT_OPENHOUSE_VERSION}/openhouse-linux-x64.tar.gz"
	)

set(_openhouse_dir "${CMAKE_BINARY_DIR}/openhouse-${XRT_OPENHOUSE_VERSION}")
set(_openhouse_archive "${_openhouse_dir}/openhouse-linux-x64.tar.gz")

if(NOT EXISTS "${_openhouse_dir}/openhouse-linux-x64/driver_lighthouse.so")
	message(STATUS "Downloading OpenHouse ${XRT_OPENHOUSE_VERSION}")
	file(
		DOWNLOAD "${XRT_OPENHOUSE_URL}" "${_openhouse_archive}"
		TLS_VERIFY ON
		INACTIVITY_TIMEOUT 60
		STATUS _openhouse_status
		)
	list(GET _openhouse_status 0 _openhouse_code)
	set(_openhouse_hash "")
	if(_openhouse_code EQUAL 0)
		file(SHA256 "${_openhouse_archive}" _openhouse_hash)
	endif()
	if(NOT _openhouse_hash STREQUAL XRT_OPENHOUSE_SHA256)
		file(REMOVE "${_openhouse_archive}")
		message(
			FATAL_ERROR
				"Could not get OpenHouse ${XRT_OPENHOUSE_VERSION} (${_openhouse_status}, SHA-256 '${_openhouse_hash}').\n"
				"Check the internet connection and build again. To build without it, set "
				"XRT_BUNDLE_OPENHOUSE to OFF, and OPENHOUSE_PATH to an unpacked release when running."
			)
	endif()
	file(ARCHIVE_EXTRACT INPUT "${_openhouse_archive}" DESTINATION "${_openhouse_dir}")
	file(REMOVE "${_openhouse_archive}")
endif()

set(XRT_OPENHOUSE_INSTALL_DIR "${CMAKE_INSTALL_FULL_DATADIR}/openhouse")
install(
	DIRECTORY "${_openhouse_dir}/openhouse-linux-x64/"
	DESTINATION "${XRT_OPENHOUSE_INSTALL_DIR}"
	USE_SOURCE_PERMISSIONS
	)
