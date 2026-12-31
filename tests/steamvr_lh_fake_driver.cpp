// Copyright 2026, Block-Flock.
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  A made up lighthouse driver for @ref tests_steamvr_lh_shutdown.c.
 *
 * It adds trackers and, like OpenHouse, updates them from its own thread until Cleanup is called. An update that has
 * already started is not held up by Deactivate.
 */

#include "openvr_driver.h"

#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <thread>
#include <vector>

namespace {

constexpr uint32_t TRACKER_COUNT = 4;

class Tracker : public vr::ITrackedDeviceServerDriver
{
public:
	uint32_t id{vr::k_unTrackedDeviceIndexInvalid};
	vr::VRInputComponentHandle_t button{vr::k_ulInvalidInputComponentHandle};
	std::atomic<bool> deactivated{false};

	vr::EVRInitError
	Activate(uint32_t object_id) override
	{
		id = object_id;
		const vr::PropertyContainerHandle_t container =
		    vr::VRProperties()->TrackedDeviceToPropertyContainer(id);
		vr::VRProperties()->SetStringProperty(container, vr::Prop_InputProfilePath_String,
		                                      "{fake}/input/tundra_tracker_profile.json");
		vr::VRDriverInput()->CreateBooleanComponent(container, "/input/trigger/click", &button);
		return vr::VRInitError_None;
	}

	void
	Deactivate() override
	{
		deactivated = true;
	}

	void
	EnterStandby() override
	{}

	void *
	GetComponent(const char *name) override
	{
		return nullptr;
	}

	void
	DebugRequest(const char *request, char *response, uint32_t size) override
	{}

	vr::DriverPose_t
	GetPose() override
	{
		vr::DriverPose_t pose = {};
		pose.poseIsValid = true;
		pose.deviceIsConnected = true;
		pose.result = vr::TrackingResult_Running_OK;
		pose.qRotation.w = 1;
		pose.qWorldFromDriverRotation.w = 1;
		pose.qDriverFromHeadRotation.w = 1;
		return pose;
	}
};

class Provider : public vr::IServerTrackedDeviceProvider
{
public:
	vr::EVRInitError
	Init(vr::IVRDriverContext *context) override
	{
		VR_INIT_SERVER_DRIVER_CONTEXT(context);
		for (uint32_t i = 0; i < TRACKER_COUNT; i++) {
			const std::string serial = "FAKE-" + std::to_string(i);
			vr::VRServerDriverHost()->TrackedDeviceAdded(
			    serial.c_str(), vr::TrackedDeviceClass_GenericTracker, &trackers[i]);
		}
		thread = std::thread([this] { run(); });
		return vr::VRInitError_None;
	}

	void
	Cleanup() override
	{
		// SteamVR deactivates all devices first, and calls this once.
		for (const Tracker &t : trackers) {
			check(t.deactivated, "Cleanup was called before all devices were deactivated");
		}
		check(thread.joinable(), "Cleanup was called twice");
		stop = true;
		thread.join();
		std::printf("fake driver: cleaned up after %u updates\n", updates);
		std::fflush(stdout);
	}

	const char *const *
	GetInterfaceVersions() override
	{
		return vr::k_InterfaceVersions;
	}

	void
	RunFrame() override
	{
		check(!stop, "RunFrame was called after Cleanup");
	}

	bool
	ShouldBlockStandbyMode() override
	{
		return false;
	}

	void
	EnterStandby() override
	{}

	void
	LeaveStandby() override
	{}

private:
	Tracker trackers[TRACKER_COUNT];
	std::thread thread;
	std::atomic<bool> stop{false};
	uint32_t updates{0};

	static void
	check(bool ok, const char *what)
	{
		if (!ok) {
			std::fprintf(stderr, "FAIL: %s\n", what);
			std::abort();
		}
	}

	void
	run()
	{
		while (!stop) {
			for (Tracker &t : trackers) {
				const vr::DriverPose_t pose = t.GetPose();
				vr::VRServerDriverHost()->TrackedDevicePoseUpdated(t.id, pose, sizeof(pose));
				vr::VRDriverInput()->UpdateBooleanComponent(t.button, updates % 2 == 0, 0);
			}
			updates++;
		}
	}
};

Provider provider;

} // namespace

extern "C" __attribute__((visibility("default"))) void *
HmdDriverFactory(const char *interface_name, int *return_code)
{
	return &provider;
}
