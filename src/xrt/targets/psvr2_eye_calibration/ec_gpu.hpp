// Copyright 2026, Mehrab Kooner
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  The Vulkan instance, device and queue psvr2-eye-calibration needs to upload its one picture.
 *
 * Cut down from PSVR2-DriverKit's hv_gpu.cpp (https://github.com/mkooner/PSVR2-DriverKit).
 */
#pragma once

#include <vulkan/vulkan.h>

#include <functional>
#include <string>
#include <vector>

namespace ec {

class Gpu
{
public:
	struct Wants
	{
		std::vector<std::string> instance_extensions;
		std::function<VkPhysicalDevice(VkInstance)> device;
		std::function<std::vector<std::string>(VkPhysicalDevice)> device_extensions;
	};

	Gpu() = default;
	Gpu(const Gpu &) = delete;
	Gpu &
	operator=(const Gpu &) = delete;
	~Gpu()
	{
		if (device != VK_NULL_HANDLE) {
			vkDestroyDevice(device, nullptr);
		}
		if (instance != VK_NULL_HANDLE) {
			vkDestroyInstance(instance, nullptr);
		}
	}

	bool
	init(const Wants &wants)
	{
		VkApplicationInfo app = {};
		app.sType = VK_STRUCTURE_TYPE_APPLICATION_INFO;
		app.pApplicationName = "psvr2-eye-calibration";
		app.apiVersion = VK_API_VERSION_1_1;
		const std::vector<const char *> ie = names(wants.instance_extensions);
		VkInstanceCreateInfo ic = {};
		ic.sType = VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO;
		ic.pApplicationInfo = &app;
		ic.enabledExtensionCount = (uint32_t)ie.size();
		ic.ppEnabledExtensionNames = ie.data();
		if (!check(vkCreateInstance(&ic, nullptr, &instance), "vkCreateInstance")) {
			return false;
		}

		physical = wants.device(instance);
		if (physical == VK_NULL_HANDLE) {
			error = "the runtime named no GPU";
			return false;
		}
		uint32_t n = 0;
		vkGetPhysicalDeviceQueueFamilyProperties(physical, &n, nullptr);
		std::vector<VkQueueFamilyProperties> families(n);
		vkGetPhysicalDeviceQueueFamilyProperties(physical, &n, families.data());
		for (family = 0; family < n && !(families[family].queueFlags & VK_QUEUE_GRAPHICS_BIT);) {
			family++;
		}
		if (family == n) {
			error = "no graphics queue";
			return false;
		}

		const float priority = 1;
		VkDeviceQueueCreateInfo qc = {};
		qc.sType = VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO;
		qc.queueFamilyIndex = family;
		qc.queueCount = 1;
		qc.pQueuePriorities = &priority;
		const std::vector<std::string> list = wants.device_extensions(physical);
		const std::vector<const char *> de = names(list);
		VkDeviceCreateInfo dc = {};
		dc.sType = VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO;
		dc.queueCreateInfoCount = 1;
		dc.pQueueCreateInfos = &qc;
		dc.enabledExtensionCount = (uint32_t)de.size();
		dc.ppEnabledExtensionNames = de.data();
		if (!check(vkCreateDevice(physical, &dc, nullptr, &device), "vkCreateDevice")) {
			return false;
		}
		vkGetDeviceQueue(device, family, 0, &queue);
		return true;
	}

	std::string error;
	VkInstance instance = VK_NULL_HANDLE;
	VkPhysicalDevice physical = VK_NULL_HANDLE;
	VkDevice device = VK_NULL_HANDLE;
	VkQueue queue = VK_NULL_HANDLE;
	uint32_t family = 0;

private:
	static std::vector<const char *>
	names(const std::vector<std::string> &list)
	{
		std::vector<const char *> out;
		for (const std::string &s : list) {
			out.push_back(s.c_str());
		}
		return out;
	}
	bool
	check(VkResult r, const char *what)
	{
		if (r != VK_SUCCESS) {
			error = std::string(what) + ": " + std::to_string((int)r);
		}
		return r == VK_SUCCESS;
	}
};

} // namespace ec
