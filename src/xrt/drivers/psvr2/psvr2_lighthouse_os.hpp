// Copyright 2026, Block-Flock and contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  What the lighthouse sync needs from the system, on Linux and Windows.
 * @ingroup drv_psvr2
 */
#pragma once

#include "openhouse_room.h"

#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <string>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
// Left over from 16 bit Windows, and in the way of good names.
#undef near
#undef far
#undef NEAR
#undef FAR
#define NEAR
#define FAR
#else
#include <fcntl.h>
#include <sched.h>
#include <signal.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>
#endif

namespace lhos {

//! The clock openhouse's room is stamped with.
inline double
monotonic_s()
{
#ifdef _WIN32
	LARGE_INTEGER now, frequency;
	QueryPerformanceCounter(&now);
	QueryPerformanceFrequency(&frequency);
	return (double)now.QuadPart / (double)frequency.QuadPart;
#else
	struct timespec ts;
	clock_gettime(CLOCK_MONOTONIC, &ts);
	return (double)ts.tv_sec + (double)ts.tv_nsec * 1e-9;
#endif
}

inline std::string
default_room_name()
{
#ifdef _WIN32
	return OPENHOUSE_ROOM_WIN32_NAME;
#else
	return OPENHOUSE_ROOM_PATH_PREFIX + std::to_string(getuid());
#endif
}

inline bool
local_time(time_t at, struct tm &out)
{
#ifdef _WIN32
	return localtime_s(&out, &at) == 0;
#else
	return localtime_r(&at, &out) != nullptr;
#endif
}

//! Opens a file to write, that programs started later don't get.
inline FILE *
open_for_writing(const std::string &path)
{
#ifdef _WIN32
	return fopen(path.c_str(), "wbN");
#else
	return fopen(path.c_str(), "we");
#endif
}

//! Moves a file over another.
inline bool
replace_file(const std::string &from, const std::string &to)
{
#ifdef _WIN32
	return MoveFileExA(from.c_str(), to.c_str(), MOVEFILE_REPLACE_EXISTING) != 0;
#else
	return rename(from.c_str(), to.c_str()) == 0;
#endif
}

inline bool
process_alive(int32_t pid)
{
	if (pid <= 0) {
		return false;
	}
#ifdef _WIN32
	if ((DWORD)pid == GetCurrentProcessId()) {
		return true;
	}
	HANDLE process = OpenProcess(SYNCHRONIZE, FALSE, (DWORD)pid);
	if (process == nullptr) {
		return GetLastError() == ERROR_ACCESS_DENIED;
	}
	const bool alive = WaitForSingleObject(process, 0) == WAIT_TIMEOUT;
	CloseHandle(process);
	return alive;
#else
	return kill(pid, 0) == 0 || errno == EPERM;
#endif
}

//! Openhouse's shared memory, to read. Nothing if there is none, or if it is too small.
class RoomMap
{
public:
	explicit RoomMap(const std::string &name)
	{
#ifdef _WIN32
		HANDLE mapping = OpenFileMappingA(FILE_MAP_READ, FALSE, name.c_str());
		if (mapping == nullptr) {
			return;
		}
		// Fails if it is smaller.
		room = (const openhouse_room *)MapViewOfFile(mapping, FILE_MAP_READ, 0, 0, sizeof(openhouse_room));
		CloseHandle(mapping); // The view keeps it.
#else
		const int fd = shm_open(name.c_str(), O_RDONLY | O_CLOEXEC, 0);
		if (fd < 0) {
			return;
		}
		struct stat st = {};
		// Reading past the end of the object would be fatal.
		if (fstat(fd, &st) == 0 && st.st_uid == getuid() && st.st_size >= (off_t)sizeof(openhouse_room)) {
			void *map = mmap(nullptr, sizeof(openhouse_room), PROT_READ, MAP_SHARED, fd, 0);
			if (map != MAP_FAILED) {
				room = (const openhouse_room *)map;
			}
		}
		close(fd);
#endif
	}

	~RoomMap()
	{
		if (room != nullptr) {
#ifdef _WIN32
			UnmapViewOfFile(room);
#else
			munmap((void *)room, sizeof(openhouse_room));
#endif
		}
	}

	RoomMap(const RoomMap &) = delete;
	RoomMap &
	operator=(const RoomMap &) = delete;

	//! False if it was written to at every try.
	bool
	copy(openhouse_room &out, int tries) const
	{
		if (room == nullptr) {
			return false;
		}
		// A seqlock, the copy is good only if nothing was written during it.
		for (int i = 0; i < tries; i++) {
			const uint32_t before = __atomic_load_n(&room->seq, __ATOMIC_ACQUIRE);
			if ((before & 1) != 0) {
#ifdef _WIN32
				Sleep(0);
#else
				sched_yield();
#endif
				continue;
			}
			memcpy(&out, (const void *)room, sizeof(out));
			__atomic_thread_fence(__ATOMIC_ACQUIRE);
			if (__atomic_load_n(&room->seq, __ATOMIC_RELAXED) == before) {
				return true;
			}
		}
		return false;
	}

private:
	const openhouse_room *room = nullptr;
};

} // namespace lhos
