// Copyright 2026, Block-Flock and contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief Runs the PS VR2 lighthouse alignment on a simulated headset, room and base stations.
 *
 * What is made up: that the headset's cameras see the base stations at all, how big the spots are, and the other
 * lights. The timing of the stations is that of the stock and of openhouse's firmware, as documented by openhouse.
 */

#include "catch_amalgamated.hpp"

#include "psvr2/psvr2_lighthouse_sync.h"
#include "psvr2/psvr2_lighthouse_os.hpp"

#include "mathx.h"
#include "openhouse_room.h"

#include <algorithm>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <random>
#include <sstream>
#include <string>
#include <vector>

namespace {

int
process_id()
{
#ifdef _WIN32
	return (int)GetCurrentProcessId();
#else
	return getpid();
#endif
}

//! What openhouse would publish, to write.
struct SharedRoom
{
#ifdef _WIN32
	static constexpr const char *PREFIX = "Local\\openhouse-room-test-";
	HANDLE mapping = nullptr;
#else
	static constexpr const char *PREFIX = "/openhouse-room-test-";
#endif
	std::string name;
	openhouse_room *room = nullptr;

	explicit SharedRoom(const std::string &name) : name(name)
	{
#ifdef _WIN32
		mapping = CreateFileMappingA(INVALID_HANDLE_VALUE, nullptr, PAGE_READWRITE, 0, sizeof(*room), name.c_str());
		REQUIRE(mapping != nullptr);
		room = (openhouse_room *)MapViewOfFile(mapping, FILE_MAP_ALL_ACCESS, 0, 0, sizeof(*room));
		REQUIRE(room != nullptr);
#else
		const int fd = shm_open(name.c_str(), O_CREAT | O_RDWR, 0600);
		REQUIRE(fd >= 0);
		REQUIRE(ftruncate(fd, sizeof(*room)) == 0);
		room = (openhouse_room *)mmap(nullptr, sizeof(*room), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
		REQUIRE(room != MAP_FAILED);
		close(fd);
#endif
	}

	~SharedRoom()
	{
#ifdef _WIN32
		UnmapViewOfFile(room);
		CloseHandle(mapping);
#else
		munmap(room, sizeof(*room));
		shm_unlink(name.c_str());
#endif
	}
};

constexpr double FRAME_S = 16683e-6;
constexpr double REV_1_0_S = 1.0 / 60.0;

M3
Rx(double deg)
{
	return Tilt(deg / kDeg, 0);
}

M3
Rydeg(double deg)
{
	return Ry(deg / kDeg);
}

struct Pose
{
	M3 R;
	V3 p;

	V3
	operator*(V3 v) const
	{
		return R * v + p;
	}

	Pose
	operator*(const Pose &o) const
	{
		return {R * o.R, R * o.p + p};
	}

	Pose
	inv() const
	{
		return {T(R), -1.0 * (T(R) * p)};
	}

	xrt_pose
	xrt() const
	{
		const Quat q = ToQuat(R);
		return {{(float)q.x, (float)q.y, (float)q.z, (float)q.w}, {(float)p.x, (float)p.y, (float)p.z}};
	}
};

/*!
 * The headset's cameras and the calibration block that describes them.
 */
struct Rig
{
	static constexpr double F = 382.0;
	static constexpr double C = 508.0;
	// Radial terms close to an equidistant fisheye lens, small others.
	double k[20] = {};
	Pose head_cam[4]; //!< Camera with OpenCV axes.
	std::vector<uint8_t> block;

	Rig()
	{
		k[0] = 0.26667;
		k[5] = 0.6;
		k[2] = 1e-4;
		k[3] = -2e-4;
		k[8] = 3e-4;
		k[12] = 0.005;
		k[13] = -0.004;

		M3 flip;
		flip.m[1][1] = flip.m[2][2] = -1;
		head_cam[0] = {Rydeg(16) * Rx(-28) * flip, {-0.029, -0.016, -0.113}};
		head_cam[1] = {Rydeg(-17) * Rx(-24) * flip, {0.030, -0.015, -0.112}};
		head_cam[2] = {Rydeg(35) * Rx(12) * flip, {-0.070, 0.040, -0.090}};
		head_cam[3] = {Rydeg(-27) * Rx(18) * flip, {0.071, 0.041, -0.091}};

		block.assign(2048, 0);
		memcpy(block.data(), "SIE\x01", 4);
		block[15] = 4;
		block[16] = 3;
		for (int i = 0; i < 4; i++) {
			const size_t at = 0x18 + i * 0xe4;
			block[at] = (uint8_t)i;
			put<uint16_t>(at + 4, 1016);
			put<uint16_t>(at + 6, 1016);
			const float K[9] = {(float)F, 0, (float)C, 0, (float)F, (float)C, 0, 0, 1};
			for (int j = 0; j < 9; j++) {
				put(at + 8 + j * 4, K[j]);
			}
			for (int j = 0; j < 20; j++) {
				put(at + 44 + j * 8, k[j]);
			}
		}
		const uint8_t pairs[3][2] = {{0, 1}, {2, 3}, {2, 0}};
		for (int i = 0; i < 3; i++) {
			const size_t at = 0x18 + 4 * 0xe4 + i * 52;
			const Pose rel = head_cam[pairs[i][1]].inv() * head_cam[pairs[i][0]];
			block[at] = pairs[i][0];
			block[at + 1] = pairs[i][1];
			put_rotation(at + 4, rel.R);
			for (int j = 0; j < 3; j++) {
				put(at + 40 + j * 4, (float)rel.p[j]);
			}
		}
		put_rotation(0x6f0, Rx(15) * head_cam[0].R * flip);

		// What the driver knows to be different from what the block says.
		const M3 head_turn = turn(0.48, -1.40, -0.48);
		const M3 camera_turn[4] = {turn(-0.11, -0.12, 0.00), turn(-0.17, 0.01, -0.12), turn(0.21, 0.11, 0.01),
		                           turn(0.08, 0.00, 0.11)};
		for (int i = 0; i < 4; i++) {
			head_cam[i] = {head_turn * camera_turn[i] * head_cam[i].R,
			               head_turn * head_cam[i].p + V3{-0.0165, 0.0039, 0}};
		}
	}

	static M3
	turn(double x, double y, double z)
	{
		const V3 v = V3{x, y, z} * (kPi / 180);
		const double a = norm(v);
		const V3 s = v * (std::sin(a / 2) / a);
		return ToM3(Quat{std::cos(a / 2), s.x, s.y, s.z});
	}

	template <typename V>
	void
	put(size_t at, V value)
	{
		memcpy(&block[at], &value, sizeof(value));
	}

	void
	put_rotation(size_t at, const M3 &R)
	{
		for (int i = 0; i < 9; i++) {
			put(at + i * 4, (float)R.m[i / 3][i % 3]);
		}
	}

	//! Point in the head to a pixel.
	bool
	project(int cam, V3 point, double &u, double &v) const
	{
		const V3 c = head_cam[cam].inv() * point;
		if (c.z < 0.15 * norm(c)) {
			return false;
		}
		const double x = c.x / c.z;
		const double y = c.y / c.z;
		const double r2 = x * x + y * y;
		const double radial = (1 + r2 * k[0]) / (1 + r2 * k[5]);
		const double dx = radial * x + 2 * k[2] * x * y + k[3] * (r2 + 2 * x * x) + k[8] * r2;
		const double dy = radial * y + 2 * k[3] * x * y + k[2] * (r2 + 2 * y * y);
		// The sensor's tilt.
		const V3 d = Tilt(k[12], 0) * V3{0, 0, 0} + V3{dx, dy, 1};
		const double rx = std::cos(k[13]) * d.x + std::sin(k[13]);
		const double rz = std::cos(k[13]) - std::sin(k[13]) * d.x;
		const double w = std::sin(k[12]) * d.y + std::cos(k[12]) * rz;
		u = F * rx / w + C;
		v = F * (std::cos(k[12]) * d.y - std::sin(k[12]) * rz) / w + C;
		return u > 12 && u < 1000 && v > 4 && v < 1000;
	}
};

struct Station
{
	const char *serial;
	Pose pose;
};

struct Lamp
{
	V3 p;
	double flicker_hz; //!< 0 if steady, else lit for half of each period.
};

enum class Light
{
	STOCK_1_0,     //!< Two 1.0 stations with the stock firmware, or openhouse's on b and c.
	OPENHOUSE_1_0, //!< More 1.0 stations with openhouse's firmware.
	GEN_2_0,
	OFF,
};

struct Sim
{
	Rig rig;
	std::mt19937 rng{1};
	std::string dir;
	std::string room_name;
	psvr2_lighthouse_sync *ls = nullptr;

	Light light = Light::OPENHOUSE_1_0;
	double exposure_s = 1000e-6;
	double clutter = 0.3;                        //!< Random spots per camera and frame.
	Pose truth = {Rydeg(37), {0.8, 0.05, -1.3}}; //!< Lighthouse to headset space.
	std::vector<Station> stations;
	std::vector<Lamp> lamps;

	std::string letters; //!< What the stations show, if the lighthouse driver says.
	bool record = false;
	double mislabelled_s = 0; //!< How long the stations are said to be 2.0 ones, all on channel 1.
	bool parked = false;      //!< The headset was put down.
	double parked_at = 0;
	V3 misplaced;             //!< How far off the lighthouse driver has the second station.
	double smear_deg = 0;     //!< How far off the second station's flashes are seen, another way each time.
	int hidden = -1;          //!< A station that isn't seen.
	bool still = false;  //!< Nothing is held or worn, all lies about.
	bool mirror = false; //!< A wall at x = 2.8 m that shows every station again, dimmer.
	Pose recentre;       //!< From where the stations are to what openhouse says.
	double t = 1000;
	uint32_t frame = 0;
	std::function<void()> each_frame = [] {};

	static Station
	station(const char *serial, V3 p)
	{
		const V3 d = V3{0, 1, 0} - p;
		const M3 R = Ry(std::atan2(-d.x, -d.z)) * Tilt(std::atan2(d.y, std::hypot(d.x, d.z)), 0);
		return {serial, {R, p}};
	}

	Sim()
	{
		static int count = 0;
		const std::string own = std::to_string(process_id());
		const auto path = std::filesystem::temp_directory_path() /
		                  ("psvr2-lighthouse-sync-" + own + "-" + std::to_string(count++));
		REQUIRE(std::filesystem::create_directory(path));
		dir = path.string();
		room_name = SharedRoom::PREFIX + own;
		stations = {
		    station("LHB-0000000A", {-2.0, 2.3, -2.0}),
		    station("LHB-0000000B", {2.0, 2.2, 1.8}),
		    station("LHB-0000000C", {1.9, 2.4, -2.1}),
		};
		lamps = {{{0, 2.5, 0.2}, 0},     {{1.5, 2.4, -1.0}, 0},   {{-2.2, 1.4, 0.5}, 0}, {{-1.2, 0.8, 2.3}, 0},
		         {{2.3, 0.9, 0.3}, 100}, {{0.4, 1.9, -2.4}, 120}, {{-2.3, 2.2, 1.9}, 0}};
		restart();
	}

	~Sim()
	{
		psvr2_lighthouse_sync_reference(&ls, nullptr);
		std::filesystem::remove_all(dir);
	}

	void
	restart()
	{
		psvr2_lighthouse_sync_reference(&ls, nullptr);
		psvr2_lighthouse_sync_params params = {};
		params.log_level = getenv("SIM_VERBOSE") != nullptr ? U_LOGGING_DEBUG : U_LOGGING_WARN;
		params.state_dir = dir.c_str();
		params.openhouse_room_name = room_name.c_str();
		params.record_dir = record ? dir.c_str() : nullptr;
		params.steady_space = getenv("STEADY") != nullptr;
		params.manual = true;
		ls = psvr2_lighthouse_sync_create(&params);
		REQUIRE(ls != nullptr);
		REQUIRE(psvr2_lighthouse_sync_set_calibration(ls, rig.block.data(), rig.block.size()));
		psvr2_lighthouse_sync_push_clock(ls, 5000000000);
	}

	//! In lighthouse space: standing, stepping and looking about.
	Pose
	head(double at) const
	{
		at = parked ? parked_at : at;
		const double yaw = 70 * std::sin(at * .37) + 30 * std::sin(at * .23 + 1);
		const double pitch = 18 * std::sin(at * .29 + .5) + 3;
		return {Rydeg(yaw) * Rx(pitch),
		        {.35 * std::sin(at * .21), 1.65 + .04 * std::sin(at * .5), .35 * std::sin(at * .17 + 2)}};
	}

	//! Whether anything of a station's light falls into the exposure that starts at @p from.
	double
	lit(size_t index, V3 eye, double from) const
	{
		const Pose &s = stations[index].pose;
		const V3 d = s.inv() * eye;
		if (d.z >= 0) {
			return 0;
		}
		const double az = std::atan2(d.x, -d.z);
		const double el = std::atan2(d.y, -d.z);
		if (std::fabs(az) > 1.05 || std::fabs(el) > 1.05) {
			return 0;
		}
		const double to = from + exposure_s;

		if (light == Light::GEN_2_0) {
			const double period = (959000 - 2000 * (double)index) / 48e6;
			for (int beam = 0; beam < 2; beam++) {
				const double angle = beam == 0 ? az - 0.6 * el - 1.05 : az + 0.6 * el + 1.05;
				double at = std::fmod((angle / (2 * kPi) + 1) * period + 0.003 * index - from, period);
				at += at < 0 ? period : 0;
				if (at < exposure_s) {
					return 3 + beam;
				}
			}
			return 0;
		}

		const int turns = light == Light::STOCK_1_0 ? 2 : (int)stations.size();
		const double offset = index * (light == Light::STOCK_1_0 ? 417e-6 : 250e-6);
		for (int64_t rev = (int64_t)(from / REV_1_0_S) - 1; rev * REV_1_0_S < to; rev++) {
			const bool active = rev % turns == (int64_t)index;
			for (int half = 0; half < 2; half++) {
				const double flash = rev * REV_1_0_S + half * REV_1_0_S / 2 + offset;
				if (flash < to && flash + 100e-6 > from) {
					return 12;
				}
				const double sweep = flash + 4000e-6 + (half == 0 ? az : el) / (2 * kPi) * REV_1_0_S;
				if (active && sweep > from && sweep < to) {
					return 3;
				}
			}
		}
		return 0;
	}

	void
	run(double seconds)
	{
		std::normal_distribution<double> noise(0, 1);
		std::uniform_real_distribution<double> uniform(0, 1);
		std::poisson_distribution<int> clutter_count(clutter);

		const double end = t + seconds;
		for (; t < end; t += FRAME_S, frame++) {
			each_frame();

			for (int i = 0; i < 2; i++) {
				const double at = t + i * FRAME_S / 2;
				Pose h = truth * head(at);
				h.p += V3{noise(rng), noise(rng), noise(rng)} * 0.0007;
				const xrt_pose pose = h.xrt();
				psvr2_lighthouse_sync_push_head_pose(ls, &pose, (int64_t)(at * 1e9));
			}

			// A tracker on the hip and one left on a table.
			const V3 hip = recentre * (still ? V3{0.3, 0.8, -0.4} : head(t).p + V3{0.05, -0.7, 0.1});
			const xrt_vec3 devices[2] = {{(float)hip.x, (float)hip.y, (float)hip.z}, {1.5f, 0.7f, 1.0f}};
			for (uint32_t i = 0; i < 2; i++) {
				psvr2_lighthouse_sync_push_device(ls, i, &devices[i], (int64_t)(t * 1e9) + 5000000000);
			}

			if (frame % 60 == 0) {
				for (size_t i = 0; i < stations.size(); i++) {
					Pose placed = stations[i].pose;
					placed.p += i == 1 ? misplaced : V3{};
					const xrt_pose pose = (recentre * placed).xrt();
					psvr2_lighthouse_sync_set_station(ls, stations[i].serial, &pose,
					                                  light == Light::GEN_2_0 ? (uint32_t)i + 1
					                                  : t < 1000 + mislabelled_s ? 1
					                                                          : 0);
					if (i < letters.size()) {
						psvr2_lighthouse_sync_set_station_letter(ls, stations[i].serial, letters[i]);
					}
				}
			}

			push_ld(noise, uniform, clutter_count);
			psvr2_lighthouse_sync_process(ls);
		}
	}

	template <typename N, typename U, typename P>
	void
	push_ld(N &noise, U &uniform, P &clutter_count)
	{
		std::vector<uint8_t> ld(36944, 0);
		const auto put16 = [&](size_t at, int v) {
			ld[at] = v & 0xff;
			ld[at + 1] = (v >> 8) & 0xff;
		};
		const auto put32 = [&](size_t at, uint32_t v) {
			put16(at, v & 0xffff);
			put16(at + 2, v >> 16);
		};
		ld[0] = 'L';
		ld[1] = 'D';
		const uint32_t t_us = (uint32_t)(int64_t)std::llround(t * 1e6);
		put32(8, t_us);

		const Pose h = head(t);
		for (int c = 0; c < 4; c++) {
			const size_t camera = 0x40 + c * (4 + 256 * 0x24);
			int count = 0;
			const auto spot = [&](double u, double v, double size) {
				const double x = (u + noise(rng) * 0.3 - 0.5) / 2;
				const double y = (v + noise(rng) * 0.3 - 0.5) / 2;
				const int left = (int)std::floor(x - size / 2);
				const int top = (int)std::floor(y - size / 2);
				if (count == 255 || left < 0 || top < 0) {
					return;
				}
				const size_t at = camera + 3 + count * 0x24;
				const uint32_t m00 = 10000;
				put16(at + 5, left);
				put16(at + 7, left + (int)size);
				put16(at + 9, top);
				put16(at + 11, top + (int)size);
				put32(at + 13, m00);
				put32(at + 17, (uint32_t)((x - left) * m00));
				put32(at + 21, (uint32_t)((y - top) * m00));
				ld[camera] = (uint8_t)++count;
			};

			double u, v;
			const V3 eye = h * rig.head_cam[c].p;
			for (size_t i = 0; i < stations.size() && light != Light::OFF; i++) {
				const double size = (int)i == hidden ? 0 : lit(i, eye, t);
				// A 1.0 station's rotors are not where its flash comes from.
				V3 from = size == 3 ? V3{0.02, -0.03, 0} : V3{};
				if (light == Light::GEN_2_0) { // As measured from a tester's.
					from = size == 3 ? V3{0.005, -0.0035, 0} : V3{-0.005, 0.0035, 0};
				}
				V3 shines = stations[i].pose * from;
				if (i == 1 && smear_deg > 0) {
					const V3 d = shines - eye;
					const V3 side = V3{-d.z, 0, d.x} * (1 / std::hypot(d.x, d.z));
					const double way = 2.4 * std::floor(t / 4.0); // For a whole flash, mostly.
					shines += (side * std::cos(way) + V3{0, std::sin(way), 0}) * (norm(d) * smear_deg / kDeg);
				}
				if (size > 0 && rig.project(c, h.inv() * shines, u, v)) {
					spot(u, v, size > 4 ? 17 / norm(stations[i].pose.p - eye) : 2);
				}
				V3 image = stations[i].pose.p;
				image.x = 2 * 2.8 - image.x;
				if (mirror && size > 4 && rig.project(c, h.inv() * image, u, v)) {
					spot(u, v, 9 / norm(image - eye));
				}
			}
			for (const Lamp &lamp : lamps) {
				const double phase = lamp.flicker_hz * t;
				if (phase - std::floor(phase) <= 0.5 && rig.project(c, h.inv() * lamp.p, u, v)) {
					spot(u, v, 5);
				}
			}
			for (int i = clutter_count(rng); i > 0; i--) {
				spot(20 + 970 * uniform(rng), 10 + 980 * uniform(rng), 1 + 4 * uniform(rng));
			}
		}

		// Overflows as the headset's does.
		psvr2_lighthouse_sync_push_ld(ls, ld.data(), ld.size(), t_us - 700,
		                              (int64_t)std::llround(t * 1e9) - 700000);
	}

	bool
	aligned() const
	{
		xrt_pose pose;
		return psvr2_lighthouse_sync_get_alignment(ls, &pose);
	}

	//! How far off a lighthouse device near the middle of the room would be, in metres.
	double
	error() const
	{
		xrt_pose pose;
		if (!psvr2_lighthouse_sync_get_alignment(ls, &pose)) {
			return 1e9;
		}
		const xrt_quat &q = pose.orientation;
		const Pose found = {ToM3(Quat{q.w, q.x, q.y, q.z}),
		                    {pose.position.x, pose.position.y, pose.position.z}};
		double worst = 0;
		for (V3 p : {V3{0, 1, 0}, V3{0.7, 1.5, 0}, V3{0, 0.1, 0.7}, V3{-0.7, 1, -0.7}}) {
			worst = std::max(worst, norm(found * (recentre * p) - truth * p));
		}
		return worst;
	}
};

} // namespace


TEST_CASE("PSVR2 lighthouse sync refuses broken input")
{
	Sim sim;
	std::vector<uint8_t> bad = sim.rig.block;
	CHECK_FALSE(psvr2_lighthouse_sync_set_calibration(sim.ls, bad.data(), 0));
	CHECK_FALSE(psvr2_lighthouse_sync_set_calibration(sim.ls, bad.data(), 0x700));
	bad[0x6f0] ^= 0xff;
	bad[0x6f3] ^= 0x3f;
	CHECK_FALSE(psvr2_lighthouse_sync_set_calibration(sim.ls, bad.data(), bad.size()));

	std::vector<uint8_t> ld(36944, 0xff);
	psvr2_lighthouse_sync_push_ld(sim.ls, ld.data(), ld.size(), 0, 0);
	ld[0] = 'L';
	ld[1] = 'D';
	psvr2_lighthouse_sync_push_ld(sim.ls, ld.data(), ld.size(), 0, 0);
	psvr2_lighthouse_sync_push_ld(sim.ls, ld.data(), 100, 0, 0);
	psvr2_lighthouse_sync_process(sim.ls);
	CHECK_FALSE(sim.aligned());
}

TEST_CASE("PSVR2 lighthouse sync aligns 1.0 base stations")
{
	Sim sim;

	SECTION("three with openhouse's firmware")
	{
		sim.light = Light::OPENHOUSE_1_0;
	}
	SECTION("three with openhouse's firmware and Sony's exposure")
	{
		sim.light = Light::OPENHOUSE_1_0;
		sim.exposure_s = 500e-6;
	}
	SECTION("two with the stock firmware")
	{
		sim.light = Light::STOCK_1_0;
		sim.stations.pop_back();
	}
	SECTION("two with the stock firmware and Sony's exposure")
	{
		sim.light = Light::STOCK_1_0;
		sim.stations.pop_back();
		sim.exposure_s = 500e-6;
	}
	SECTION("exposures nobody told about")
	{
		sim.exposure_s = GENERATE(400e-6, 450e-6, 550e-6, 600e-6);
	}

	// Two take longer to tell from their mirror image.
	sim.run(sim.stations.size() == 2 ? 240 : 150);
	CAPTURE(sim.error());
	CHECK(sim.error() < 0.03);
}

TEST_CASE("PSVR2 lighthouse sync aligns within a minute")
{
	Sim sim;
	sim.rng.seed(GENERATE(1, 2, 3, 4, 5, 6));
	SECTION("three stations") {}
	SECTION("four stations")
	{
		sim.stations.push_back(Sim::station("LHB-0000000D", {-1.9, 2.1, 2.0}));
	}
	SECTION("another order")
	{
		std::swap(sim.stations[0], sim.stations[2]);
	}
	SECTION("a mirror on the wall")
	{
		sim.mirror = true;
	}
	const double from = sim.t;
	while (!sim.aligned() && sim.t < from + 60) {
		sim.run(1);
	}
	CAPTURE(sim.t - from, sim.error());
	REQUIRE(sim.aligned());
	CHECK(sim.error() < 0.15);
	sim.run(120);
	CAPTURE(sim.error());
	CHECK(sim.error() < 0.04);
}

TEST_CASE("PSVR2 lighthouse sync isn't put off by 1.0 stations that pass for 2.0 ones at first")
{
	Sim sim;
	sim.mislabelled_s = GENERATE(3, 40);
	sim.light = Light::STOCK_1_0;
	sim.exposure_s = 480e-6;
	sim.stations = {Sim::station("LHB-0000000A", {-1.9, 2.1, -1.0}), Sim::station("LHB-0000000B", {1.9, 2.1, -0.9})};
	sim.run(240);
	CAPTURE(sim.error());
	CHECK(sim.error() < 0.05);
}

TEST_CASE("PSVR2 lighthouse sync doesn't swap two stations while the headset lies still")
{
	Sim sim;
	sim.rng.seed(GENERATE(1, 2, 3));
	sim.light = Light::STOCK_1_0;
	sim.exposure_s = 480e-6;
	sim.stations = {Sim::station("LHB-0000000A", {-1.9, 2.1, -1.0}), Sim::station("LHB-0000000B", {1.9, 2.1, -0.9})};
	sim.run(240);
	REQUIRE(sim.error() < 0.3);
	// Where it sees both.
	sim.parked_at = sim.t;
	while (std::fabs(70 * std::sin(sim.parked_at * .37) + 30 * std::sin(sim.parked_at * .23 + 1)) > 5) {
		sim.parked_at += 0.05;
	}
	sim.run(sim.parked_at - sim.t);
	sim.parked = sim.still = true;
	sim.misplaced = {0.03, 0.12, 0.03}; // Never perfect, so the right way round doesn't fit perfectly either.
	for (int i = 0; i < 15; i++) {
		// It jumps as it's put down, and what was seen before is gone.
		if (i == 0) {
			sim.truth = Pose{Rydeg(2), {0.3, 0, 0.3}} * sim.truth;
		}
		sim.run(10);
		CAPTURE(i, sim.error());
		CHECK(sim.error() < 0.3);
	}
}

// As a tester had it: two stations across from each other, which look alike when swapped.
TEST_CASE("PSVR2 lighthouse sync tells two stations across the room apart")
{
	Sim sim;
	sim.rng.seed(GENERATE(1, 2, 3, 4));
	sim.light = Light::STOCK_1_0;
	sim.exposure_s = 480e-6;
	sim.stations = {Sim::station("LHB-0000000A", {-1.9, 2.1, -1.0}), Sim::station("LHB-0000000B", {1.9, 2.1, -0.9})};
	SECTION("by the hands") {}
	SECTION("by their letters")
	{
		sim.still = true;
		sim.letters = "bc";
	}
	SECTION("in the other order")
	{
		sim.still = true;
		std::swap(sim.stations[0], sim.stations[1]);
		sim.letters = "bA";
	}
	const double from = sim.t;
	while (!sim.aligned() && sim.t < from + 240) {
		sim.run(1);
	}
	CAPTURE(sim.t - from, sim.error());
	REQUIRE(sim.aligned());
	CHECK(sim.error() < 0.3);
	sim.still = true; // The hands rest now, and nothing may swap.
	for (int i = 0; i < 12; i++) {
		sim.run(10);
		CAPTURE(i, sim.error());
		CHECK(sim.error() < 0.3);
	}
}

TEST_CASE("PSVR2 lighthouse sync measures a headset it doesn't know")
{
	Sim sim;
	const M3 off = Rig::turn(0.5, -1.0, 0.4);
	for (Pose &c : sim.rig.head_cam) {
		c = {off * c.R, off * c.p};
	}
	sim.run(400);
	CAPTURE(sim.error());
	CHECK(sim.error() < 0.05);

	// And has it right from the start the next time.
	sim.truth = {Rydeg(-120), {-0.4, 0.05, 0.9}};
	sim.t += 100;
	sim.restart();
	const double from = sim.t;
	while (!sim.aligned() && sim.t < from + 60) {
		sim.run(1);
	}
	CAPTURE(sim.t - from, sim.error());
	CHECK(sim.error() < 0.08);
}

//! Two stations, as with them the cameras' own errors can't be told from where things are without looking for them.
TEST_CASE("PSVR2 lighthouse sync measures each camera of a headset it doesn't know")
{
	Sim sim;
	sim.stations.resize(2);
	const V3 off[4] = {{-0.15, -0.05, 0}, {-0.05, -0.3, -0.1}, {0.25, 0.65, 0.35}, {-0.05, -0.4, -0.25}};
	for (int i = 0; i < 4; i++) {
		sim.rig.head_cam[i].R = Rig::turn(off[i].x, off[i].y, off[i].z) * sim.rig.head_cam[i].R;
	}
	sim.run(100);
	CAPTURE(sim.error());
	REQUIRE(sim.error() < 0.06);
	double worst = 0;
	for (int i = 0; i < 20; i++) {
		sim.run(10);
		worst = std::max(worst, i >= 10 ? sim.error() : 0.0);
	}
	CAPTURE(worst);
	CHECK(worst < 0.03);
}

TEST_CASE("PSVR2 lighthouse sync isn't too picky with a headset it knows")
{
	// Once a tester's headset was well measured, one station was seen worse, and it never aligned again. Here it
	// only took long, 86 s instead of 52.
	Sim sim;
	sim.stations.pop_back();
	sim.letters = "bA";
	sim.run(400);
	REQUIRE(sim.error() < 0.08);
	size_t kept = 0;
	for (const auto &entry : std::filesystem::directory_iterator(sim.dir)) {
		kept += entry.path().filename().string().rfind("headset-", 0) == 0;
	}
	REQUIRE(kept == 1);

	sim.smear_deg = 0.8;
	sim.t += 100;
	sim.restart();
	const double from = sim.t;
	while (!sim.aligned() && sim.t < from + 70) {
		sim.run(1);
	}
	CAPTURE(sim.t - from, sim.error());
	CHECK(sim.error() < 0.08);
}

TEST_CASE("PSVR2 lighthouse sync starts over when asked")
{
	Sim sim;
	sim.run(400);
	REQUIRE(sim.error() < 0.05);
	const auto kept = [&] {
		size_t n = 0;
		for (const auto &entry : std::filesystem::directory_iterator(sim.dir)) {
			n += entry.path().filename().string().rfind("headset-", 0) == 0;
		}
		return n;
	};
	REQUIRE(kept() == 1);

	psvr2_lighthouse_sync_start_over(sim.ls);
	sim.run(0.1);
	CHECK_FALSE(sim.aligned());
	CHECK(kept() == 0);
	const double from = sim.t;
	while (!sim.aligned() && sim.t < from + 90) {
		sim.run(1);
	}
	CAPTURE(sim.t - from, sim.error());
	CHECK(sim.error() < 0.08);
}

TEST_CASE("PSVR2 lighthouse sync goes along when openhouse measures from somewhere else")
{
	Sim sim;
	sim.run(150);
	REQUIRE(sim.error() < 0.04);
	sim.recentre = {Rydeg(75), {1.5, -0.4, 0.7}};
	sim.run(1.5);
	CAPTURE(sim.error());
	CHECK(sim.error() < 0.05);
	sim.run(60);
	CAPTURE(sim.error());
	CHECK(sim.error() < 0.04);
}

TEST_CASE("PSVR2 lighthouse sync keeps still while the stations are out of sight")
{
	Sim sim;
	sim.run(150);
	REQUIRE(sim.error() < 0.04);
	sim.light = Light::OFF;
	sim.run(300);
	CAPTURE(sim.error());
	CHECK(sim.error() < 0.05);
	sim.light = Light::OPENHOUSE_1_0;
	sim.run(60);
	CAPTURE(sim.error());
	CHECK(sim.error() < 0.04);
}

TEST_CASE("PSVR2 lighthouse sync aligns 2.0 base stations")
{
	Sim sim;
	sim.light = Light::GEN_2_0;
	sim.run(120);
	CAPTURE(sim.error());
	CHECK(sim.error() < 0.03);
}

//! Two stations a metre away, a headset whose cameras sit a degree off, and much else that shines. As a tester had it.
TEST_CASE("PSVR2 lighthouse sync aligns 2.0 base stations up close with a headset it doesn't know")
{
	Sim sim;
	sim.light = Light::GEN_2_0;
	sim.clutter = GENERATE(0.3, 4.0);
	sim.stations = {Sim::station("LHB-0000000A", {-1.0, 2.0, -0.9}), Sim::station("LHB-0000000B", {1.1, 1.7, 0.6})};
	// Right beside one, and never off for long.
	sim.lamps.push_back({{1.1, 1.62, 0.55}, 0});
	const V3 off[4] = {{0.4, -0.05, 1.15}, {0.5, -0.2, 1.15}, {0.95, -0.05, 1.05}, {1.2, -0.2, 0.9}};
	for (int i = 0; i < 4; i++) {
		sim.rig.head_cam[i].R = Rig::turn(off[i].x, off[i].y, off[i].z) * sim.rig.head_cam[i].R;
	}
	double worst = 0;
	for (int i = 0; i < 24; i++) {
		sim.run(10);
		const double error = sim.error();
		CHECK((error > 1e8 || error < 0.06));
		worst = std::max(worst, i >= 12 ? error : 0.0);
	}
	CAPTURE(worst);
	CHECK(worst < 0.03);
}

TEST_CASE("PSVR2 lighthouse sync does not align 2.0 base stations to other lights")
{
	Sim sim;
	sim.light = Light::GEN_2_0;
	sim.clutter = 4;
	std::uniform_real_distribution<double> uniform(0, 1);
	std::mt19937 rng(GENERATE(101, 103, 107));
	for (int i = 0; i < 8; i++) {
		const double at = uniform(rng) * 2 * kPi;
		const double height = 0.3 + 2.2 * uniform(rng);
		sim.lamps.push_back({{2.5 * std::cos(at), height, 2.5 * std::sin(at)}, 4 + 20 * uniform(rng)});
	}
	sim.stations.pop_back();
	SECTION("beside base stations") {}
	SECTION("with one of two out of sight")
	{
		// It is said to be there, but isn't.
		sim.hidden = 1;
	}
	for (int i = 0; i < 15; i++) {
		sim.run(10);
		const double error = sim.error();
		CHECK((error > 1e8 || error < 0.06));
	}
}

TEST_CASE("PSVR2 lighthouse sync does not align to lamps")
{
	Sim sim;
	sim.light = Light::OFF;
	sim.run(150);
	CHECK_FALSE(sim.aligned());
}

TEST_CASE("PSVR2 lighthouse sync does not align to blinking lights")
{
	// Lit for about as long as a base station is seen, as lamps are that go in and out of view.
	Sim sim;
	sim.clutter = 1;
	std::uniform_real_distribution<double> uniform(0, 1);
	std::mt19937 rng(GENERATE(101, 103));
	for (int i = 0; i < 8; i++) {
		const double at = uniform(rng) * 2 * kPi;
		const double height = 0.3 + 2.2 * uniform(rng);
		sim.lamps.push_back({{2.5 * std::cos(at), height, 2.5 * std::sin(at)}, 0.25 + 0.75 * uniform(rng)});
	}
	SECTION("beside base stations") {}
	SECTION("alone")
	{
		sim.light = Light::OFF;
	}
	for (int i = 0; i < 15; i++) {
		sim.run(10);
		const double error = sim.error();
		CHECK((error > 1e8 || error < 0.03));
	}
}

TEST_CASE("PSVR2 lighthouse sync follows the headset's drift")
{
	Sim sim;
	sim.run(150);
	REQUIRE(sim.error() < 0.03);

	// 12 cm and 3 degrees in four minutes.
	const Pose start = sim.truth;
	const double from = sim.t;
	sim.each_frame = [&] {
		const double f = std::min((sim.t - from) / 240, 1.0);
		sim.truth = Pose{Rydeg(3 * f), V3{0.12, 0, 0} * f} * start;
	};
	sim.run(240);
	CAPTURE(sim.error());
	CHECK(sim.error() < 0.06);
	sim.run(120);
	CAPTURE(sim.error());
	CHECK(sim.error() < 0.03);
}

TEST_CASE("PSVR2 lighthouse sync finds a new headset space after a restart")
{
	Sim sim;
	sim.run(150);
	REQUIRE(sim.error() < 0.03);

	sim.truth = {Rydeg(-120), {-0.4, 0.05, 0.9}};
	sim.t += 100;
	sim.restart();
	sim.run(150);
	CAPTURE(sim.error());
	CHECK(sim.error() < 0.03);
}

TEST_CASE("PSVR2 lighthouse sync follows a jump of the headset's space")
{
	Sim sim;
	sim.run(150);
	REQUIRE(sim.error() < 0.03);

	const auto jump = [&](Pose to) {
		sim.truth = to;
		sim.run(0.5);
		// How far the head got while there were no poses is in there.
		CAPTURE(sim.error());
		CHECK(sim.error() < 0.3);
		sim.run(120);
		CAPTURE(sim.error());
		CHECK(sim.error() < 0.03);
	};

	SECTION("at once")
	{
		jump({Rydeg(-50), {-0.4, 0.05, 0.9}});
	}
	SECTION("while the poses stop, as when see-through is switched")
	{
		sim.t += 1.13;
		jump(Pose{Rydeg(0), {0.9, -0.5, 0.4}} * sim.truth);
	}
}

namespace {

//! Pushes what was recorded, returns the last alignment.
bool
replay(const std::string &file, psvr2_lighthouse_sync *ls, const std::string &room_name, xrt_pose &out)
{
	const auto unhex = [](const std::string &hex) {
		std::vector<uint8_t> data;
		for (size_t i = 0; i + 1 < hex.size(); i += 2) {
			data.push_back((uint8_t)std::stoi(hex.substr(i, 2), nullptr, 16));
		}
		return data;
	};

	SharedRoom shared(room_name);
	openhouse_room *room = shared.room;

	FILE *track = getenv("TRACK") != nullptr ? fopen(getenv("TRACK"), "w") : nullptr;
	int64_t told_us = 0;
	std::ifstream in(file);
	REQUIRE(in);
	std::string line;
	while (std::getline(in, line)) {
		std::istringstream s(line);
		std::string kind;
		s >> kind;
		if (kind == "C") {
			std::string hex;
			s >> hex;
			const std::vector<uint8_t> data = unhex(hex);
			psvr2_lighthouse_sync_set_calibration(ls, data.data(), data.size());
		} else if (kind == "K") {
			int64_t clock = 0;
			s >> clock;
			psvr2_lighthouse_sync_push_clock(ls, clock);
		} else if (kind == "P") {
			int64_t at = 0;
			xrt_pose p;
			s >> at >> p.orientation.w >> p.orientation.x >> p.orientation.y >> p.orientation.z;
			s >> p.position.x >> p.position.y >> p.position.z;
			psvr2_lighthouse_sync_push_head_pose(ls, &p, at);
		} else if (kind == "S") {
			std::string serial;
			uint32_t channel = 0;
			xrt_pose p;
			s >> serial >> channel;
			s >> p.orientation.w >> p.orientation.x >> p.orientation.y >> p.orientation.z;
			s >> p.position.x >> p.position.y >> p.position.z;
			psvr2_lighthouse_sync_set_station(ls, serial.c_str(), &p, channel);
		} else if (kind == "M") {
			std::string serial;
			char letter = 0;
			s >> serial >> letter;
			psvr2_lighthouse_sync_set_station_letter(ls, serial.c_str(), letter);
		} else if (kind == "A") {
			psvr2_lighthouse_sync_start_over(ls);
		} else if (kind == "D") {
			uint32_t device = 0;
			int64_t at = 0;
			xrt_vec3 p;
			s >> device >> at >> p.x >> p.y >> p.z;
			psvr2_lighthouse_sync_push_device(ls, device, &p, at);
		} else if (kind == "R") {
			std::string hex;
			s >> hex;
			const std::vector<uint8_t> data = unhex(hex);
			if (data.size() == sizeof(*room)) {
				memcpy(room, data.data(), data.size());
				room->pid = process_id();
			}
		} else if (kind == "L") {
			int64_t t_us = 0;
			s >> t_us;
			std::vector<uint8_t> ld(36944, 0);
			ld[0] = 'L';
			ld[1] = 'D';
			for (size_t c = 0; c < 4; c++) {
				std::string camera;
				s >> camera;
				const size_t at = 0x40 + c * (3 + 256 * 0x24 + 1);
				const std::vector<uint8_t> leds = unhex(camera.substr(camera.find(':') + 1));
				ld[at] = (uint8_t)std::stoi(camera);
				std::copy(leds.begin(), leds.end(), ld.begin() + (long)at + 3);
			}
			if (room->magic != 0) {
				room->beat = lhos::monotonic_s();
			}
			psvr2_lighthouse_sync_push_ld(ls, ld.data(), ld.size(), 0, t_us * 1000);
			psvr2_lighthouse_sync_process(ls);
			// What was shown when, to judge it from outside.
			if (track != nullptr && (t_us >= told_us + 1000000 || t_us < told_us)) {
				told_us = t_us;
				xrt_pose p;
				const bool have = psvr2_lighthouse_sync_get_alignment(ls, &p);
				fprintf(track, "%.3f %d %.7f %.7f %.7f %.7f %.5f %.5f %.5f\n", (double)t_us * 1e-6, have,
				        have ? p.orientation.w : 1, have ? p.orientation.x : 0, have ? p.orientation.y : 0,
				        have ? p.orientation.z : 0, have ? p.position.x : 0, have ? p.position.y : 0,
				        have ? p.position.z : 0);
			}
		}
	}
	if (track != nullptr) {
		fclose(track);
	}
	return psvr2_lighthouse_sync_get_alignment(ls, &out);
}

} // namespace

TEST_CASE("PSVR2 lighthouse sync records what it needs to run again")
{
	Sim sim;
	sim.record = true;
	sim.restart();
	sim.run(100);
	REQUIRE(sim.error() < 0.03);
	psvr2_lighthouse_sync_reference(&sim.ls, nullptr);

	std::string file;
	for (const auto &entry : std::filesystem::directory_iterator(sim.dir)) {
		if (entry.path().filename().string().rfind("recording-", 0) == 0) {
			file = entry.path().string();
		} else {
			std::filesystem::remove(entry.path());
		}
	}
	REQUIRE(!file.empty());

	sim.record = false;
	sim.restart();
	xrt_pose found;
	REQUIRE(replay(file, sim.ls, sim.room_name, found));
	CHECK(sim.error() < 0.03);
}

// RECORD_TO=folder gets a recording of a simulated room, to feed something else with.
TEST_CASE("Record a simulated room", "[.][record]")
{
	REQUIRE(getenv("RECORD_TO") != nullptr);
	Sim sim;
	psvr2_lighthouse_sync_reference(&sim.ls, nullptr);
	const std::string own = std::exchange(sim.dir, getenv("RECORD_TO"));
	sim.record = true;
	sim.restart();
	sim.dir = own;
	sim.run(100);
	CHECK(sim.error() < 0.03);
}

// TRACK=file gets the alignment once a second.
// SIM_VERBOSE=1 REPLAY=recording.txt tests_psvr2_lighthouse_sync "[replay]"
TEST_CASE("Replay a recording from a real headset", "[.][replay]")
{
	REQUIRE(getenv("REPLAY") != nullptr);
	Sim sim;
	// A new one without the simulated headset's calibration.
	psvr2_lighthouse_sync_reference(&sim.ls, nullptr);
	psvr2_lighthouse_sync_params params = {};
	params.log_level = U_LOGGING_DEBUG;
	params.diagnose = true;
	if (getenv("STATE") != nullptr) { // What was kept from earlier sessions.
		using Copy = std::filesystem::copy_options;
		std::filesystem::copy(getenv("STATE"), sim.dir, Copy::overwrite_existing | Copy::recursive);
	}
	params.state_dir = sim.dir.c_str();
	params.openhouse_room_name = sim.room_name.c_str();
	params.steady_space = getenv("STEADY") != nullptr; // For ones from Windows.
	params.manual = true;
	sim.ls = psvr2_lighthouse_sync_create(&params);
	xrt_pose found = XRT_POSE_IDENTITY;
	const bool aligned = replay(getenv("REPLAY"), sim.ls, sim.room_name, found);
	printf("%s\n", aligned ? "aligned" : "never aligned");
}

TEST_CASE("PSVR2 lighthouse sync uses openhouse's room")
{
	Sim sim;
	SharedRoom shared(sim.room_name);
	openhouse_room *room = shared.room;

	room->magic = OPENHOUSE_ROOM_MAGIC;
	room->version = OPENHOUSE_ROOM_VERSION;
	room->pid = process_id();
	strcpy(room->room, "first");
	room->count = (int)sim.stations.size();
	for (size_t i = 0; i < sim.stations.size(); i++) {
		openhouse_room_base &b = room->bases[i];
		const Quat q = ToQuat(sim.stations[i].pose.R);
		strcpy(b.serial, sim.stations[i].serial);
		b.visible = b.placed = 1;
		b.sigma = 0.002;
		for (int j = 0; j < 3; j++) {
			b.p[j] = sim.stations[i].pose.p[j];
		}
		b.q[0] = q.w;
		b.q[1] = q.x;
		b.q[2] = q.y;
		b.q[3] = q.z;
	}
	sim.each_frame = [&] {
		room->beat = lhos::monotonic_s();
	};

	room->settled = 0;
	room->epoch = 0;

	// Still learning where one of them is. Its flashes fit nothing known, so it may not align yet, but not wrongly.
	room->bases[2].sigma = 0.5;
	room->bases[2].p[0] += 1.0;
	for (int i = 0; i < 9; i++) {
		sim.run(10);
		CAPTURE(i, sim.error());
		CHECK((!sim.aligned() || sim.error() < 0.04));
	}

	room->settled = 1;
	room->epoch = 1;
	room->bases[2].sigma = 0.002;
	room->bases[2].p[0] -= 1.0;
	sim.run(180);
	CAPTURE(sim.error());
	CHECK(sim.error() < 0.04);
}
