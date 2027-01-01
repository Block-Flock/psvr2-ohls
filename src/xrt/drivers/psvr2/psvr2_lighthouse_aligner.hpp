// Copyright 2026, Block-Flock and contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Runs the flash timing engine on what the driver gets: tracks lights, reads openhouse's room, remembers the
 *         headset, and moves what is shown gently.
 * @ingroup drv_psvr2
 */
#pragma once

#include "openhouse_room.h"
#include "psvr2_lighthouse_os.hpp"
#include "psvr2_lighthouse_timing.hpp"

#include <cinttypes>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <sstream>

namespace lhtiming {

//! Reads a consistent copy of the room openhouse publishes, false if there is none that's alive.
inline bool
read_room(const std::string &name, double host_now, openhouse_room &out)
{
	const bool ok = lhos::RoomMap(name).copy(out, 100);
	return ok && out.magic == OPENHOUSE_ROOM_MAGIC && out.version == OPENHOUSE_ROOM_VERSION && out.beat > 0 &&
	       host_now - out.beat < 3.0 && host_now - out.beat > -1.0;
}

class Aligner
{
public:
	using Log = std::function<void(const std::string &)>;

	struct Light
	{
		V3 ray; //!< In the camera.
		double area;
	};

	Engine engine;

	Aligner(std::string room_name, std::string state_dir, double exposure_us, Log log)
	    : room_name(std::move(room_name)), state_dir(std::move(state_dir)), log(std::move(log))
	{
		engine.exposure_us = exposure_us > 0 ? exposure_us : 1000;
		engine.exposure_known = exposure_us > 0;
	}

	//! Cameras in the head. The calibration block tells headsets apart.
	void
	set_cameras(const M3 R[4], const V3 t[4], const uint8_t *block, size_t size)
	{
		uint64_t hash = 1469598103934665603ull;
		for (size_t i = 0; i < size; i++) {
			hash = (hash ^ block[i]) * 1099511628211ull;
		}
		char name[64];
		snprintf(name, sizeof(name), "/headset-%016" PRIx64 ".txt", hash);
		state_path = state_dir + name;
		for (int i = 0; i < 4; i++) {
			cam_R[i] = R[i];
			cam_t[i] = t[i];
		}
		load();
	}

	//! As if this headset and room were new, for when something isn't right.
	void
	start_over()
	{
		log("lighthouse: starting over, as asked");
		if (!state_path.empty()) {
			std::error_code ignored;
			std::filesystem::remove(state_path, ignored);
		}
		engine.start_over();
		shown_valid = false;
		jumps_done = engine.jumps;
	}

	void
	push_head(double t, const Quat &q, V3 p)
	{
		if (!heads.empty()) {
			const Head &a = heads.back();
			const double dt = t - a.t;
			if (dt <= 0) {
				if (dt > -1.0) {
					return;
				}
				heads.clear(); // The headset's clock started over.
			} else if (dt > 0.5 || norm(p - a.p) > 0.1 + 3.0 * dt ||
			           QuatDeg(a.q, q) > 5.0 + 500.0 * dt) {
				engine.push_break(t, a.q, a.p, q, p, dt);
				heads.clear();
				for (auto &v : tracks) {
					v.clear();
				}
			} else {
				speed = std::max(speed * 0.98, std::min(norm(p - a.p) / dt, 2.0));
				turning = std::max(turning * 0.98, std::min(QuatDeg(a.q, q) / dt, 200.0));
			}
		}
		heads.push_back({t, q, p});
		while (heads.size() > 600) {
			heads.pop_front();
		}
		engine.push_head(t, p);
	}

	void
	push_device(uint32_t id, double t, V3 p)
	{
		engine.push_device(id, t, p);
	}

	//! False if the head wasn't known at that time yet, then give it again later.
	bool
	push_frame(double t, const std::vector<Light> lights[4])
	{
		if (heads.empty() || heads.back().t < t) {
			return false;
		}
		size_t i = heads.size() - 1;
		while (i > 0 && heads[i - 1].t > t) {
			i--;
		}
		if (i == 0 || heads[i].t - heads[i - 1].t > 0.1) {
			return true;
		}
		const Head &a = heads[i - 1], &b = heads[i];
		const double s = (t - a.t) / (b.t - a.t);
		const M3 H = ToM3(Slerp(a.q, b.q, s));
		const V3 p = a.p + (b.p - a.p) * s;
		frame++;

		std::vector<Burst> ended;
		for (int c = 0; c < 4; c++) {
			auto &all = tracks[c];
			for (auto it = all.begin(); it != all.end();) {
				if (t - it->t1 > GAP_S) {
					finish(*it, ended);
					it = all.erase(it);
				} else {
					++it;
				}
			}
			const M3 R = H * cam_R[c];
			const V3 o = p + H * cam_t[c];
			const size_t old = all.size();
			std::vector<std::pair<size_t, V3>> to;
			for (const Light &l : lights[c]) {
				const V3 d = R * l.ray;
				double best = std::cos(2.0 / kDeg);
				size_t which = SIZE_MAX;
				for (size_t j = 0; j < old; j++) {
					const double k = dot(d, all[j].last);
					if (k > best) {
						best = k;
						which = j;
					}
				}
				if (which == SIZE_MAX) {
					which = all.size();
					Track n;
					n.t0 = n.t1 = t;
					n.f0 = frame;
					n.camera = c;
					n.last = d;
					all.push_back(n);
				}
				Track &k = all[which];
				k.t1 = t;
				k.area = std::max(k.area, l.area);
				if (k.seen == 0 || k.f1 != frame) {
					k.f1 = frame;
					k.seen++;
				}
				if (t - k.t0 <= LONGEST_S) {
					k.o += o;
					k.d += d;
					k.n++;
					k.heads.push_back(H);
				}
				to.push_back({which, d});
			}
			// Once all were compared to where the tracks had been.
			for (const auto &[which, d] : to) {
				all[which].last = d;
			}
		}
		std::sort(ended.begin(), ended.end(), [](const Burst &x, const Burst &y) { return x.t1 < y.t1; });
		for (const Burst &b2 : ended) {
			engine.push_burst(b2);
		}
		return true;
	}

	//! @p reported is what the lighthouse driver says, for when openhouse publishes no room.
	void
	update_stations(const Stations &reported, double host_now)
	{
		openhouse_room room;
		Stations next = reported;
		if (read_room(room_name, host_now, room)) {
			next.clear();
			last_room = host_now;
			int waking = 0;
			for (int i = 0; i < std::min(room.count, OPENHOUSE_ROOM_MAX_BASES); i++) {
				const openhouse_room_base &b = room.bases[i];
				const double n = b.q[0] * b.q[0] + b.q[1] * b.q[1] + b.q[2] * b.q[2] + b.q[3] * b.q[3];
				if (b.visible && b.placed && b.sigma >= 0 && b.sigma <= 0.025 && n > 0.9 && n < 1.1 &&
				    std::isfinite(b.p[0] + b.p[1] + b.p[2])) {
					next[std::string(b.serial, strnlen(b.serial, sizeof(b.serial)))] = {
					    V3{b.p[0], b.p[1], b.p[2]}, ToM3(Quat{b.q[0], b.q[1], b.q[2], b.q[3]})};
				} else if (b.visible) {
					waking++;
				}
			}
			engine.unplaced = waking;
		} else if (host_now - last_room < 5) {
			return; // Openhouse is busy or starting again, the room is still there.
		}
		stations = next.size();
		engine.set_stations(next);
	}

	//! Moves what is shown towards what was found. Once per round.
	void
	step(double host_now)
	{
		const double dt = std::clamp(host_now - last_step, 0.0, 0.1);
		last_step = host_now;
		report(host_now);
		if (!engine.have || heads.empty()) {
			return;
		}
		if (engine.jumps != jumps_done) {
			jumps_done = engine.jumps;
			shown_valid = false; // Right away, it's the headset's space that moved.
		} else if (engine.state != Engine::State::LOCKED && shown_valid) {
			return; // The last one is still the best there is.
		}
		const V3 head = heads.back().p;
		const V3 raw = engine.now.inv(head);
		const M3 to = engine.now.R();
		const V3 was = shown_R * raw + shown_t;
		const double off = norm(was - head), deg = RotDeg(shown_R * T(to));
		double part = 1;
		if (shown_valid && off < 0.3 && deg < 10) {
			// Hands shouldn't be seen to slide, so most of it is done while the head moves.
			const double m = (0.005 + 0.08 * speed) * dt, d = (0.1 + 0.04 * turning + 3 * speed) * dt;
			part = std::min({1.0, off > 0 ? m / off : 1.0, deg > 0 ? d / deg : 1.0});
		}
		const M3 R = part < 1 ? ToM3(Slerp(ToQuat(shown_R), ToQuat(to), part)) : to;
		shown_t = was + (head - was) * part - R * raw;
		shown_R = R;
		shown_valid = true;
	}

	bool shown_valid = false;
	M3 shown_R;
	V3 shown_t;

private:
	static constexpr double GAP_S = 0.05;
	static constexpr double LONGEST_S = 2.0;

	struct Head
	{
		double t;
		Quat q;
		V3 p;
	};
	struct Track
	{
		double t0 = 0, t1 = 0, area = 0;
		int camera = 0;
		uint32_t f0 = 0, f1 = 0, seen = 0, n = 0;
		V3 last, o, d;
		std::vector<M3> heads;
	};

	std::string room_name, state_dir, state_path;
	Log log;
	M3 cam_R[4];
	V3 cam_t[4];
	std::deque<Head> heads;
	std::vector<Track> tracks[4];
	uint32_t frame = 0;
	double speed = 0, turning = 0;
	size_t stations = 0;
	double last_room = -1e18, last_step = 0;
	double next_report = 0, next_save = 0, locked_since = -1;
	Engine::State told = Engine::State::SEARCHING;
	int told_corrected = 0, jumps_done = 0;

	void
	finish(const Track &k, std::vector<Burst> &out) const
	{
		if (k.t1 - k.t0 > LONGEST_S || k.n < 3) {
			return;
		}
		Burst b;
		b.t0 = k.t0;
		b.t1 = k.t1;
		b.share = (double)k.seen / (double)(k.f1 - k.f0 + 1);
		b.o = k.o * (1.0 / k.n);
		b.d = k.d * (1.0 / norm(k.d));
		b.head = k.heads[k.heads.size() / 2];
		b.area = k.area;
		b.camera = k.camera;
		out.push_back(b);
	}

	void
	report(double host_now)
	{
		const auto &s = engine.stats;
		char line[320];
		if (engine.state != told) {
			if (engine.state == Engine::State::LOCKED) {
				snprintf(line, sizeof(line), "lighthouse: LOCKED after %.1f s, %zu stations", s.searching_s,
				         engine.offset.size());
				locked_since = host_now;
			} else {
				snprintf(line, sizeof(line), "lighthouse: %s",
				         engine.state == Engine::State::RECOVERING
				             ? "headset tracking jumped or drifted off, checking (hands stay where they were)"
				             : "searching");
			}
			told = engine.state;
			log(line);
			next_report = host_now + 10;
		}
		if (s.corrected != told_corrected) {
			told_corrected = s.corrected;
			log("lighthouse: replaced the alignment by one that fits clearly better");
		}
		if (host_now >= next_report) {
			next_report = host_now + 10;
			if (engine.state == Engine::State::LOCKED) {
				snprintf(line, sizeof(line),
				         "lighthouse: locked, error %.2f deg, %.0f%% of flashes explained, beat %.3f s, "
				         "locks %d breaks %d kept %d lost %d corrected %d",
				         s.error_deg, 100 * s.explained, engine.period, s.locks, s.breaks, s.kept, s.lost,
				         s.corrected);
			} else {
				snprintf(line, sizeof(line), "lighthouse: waiting %s (%zu stations placed, %d flashes seen)",
				         s.waiting, stations, s.flashes);
			}
			log(line);
		}
		if (engine.state == Engine::State::LOCKED && host_now - locked_since > 180 && host_now >= next_save) {
			next_save = host_now + 60;
			save();
		}
	}

	void
	load()
	{
		std::ifstream in(state_path);
		std::string tag;
		int version = 0;
		if (!(in >> tag >> version) || tag != "psvr2-lighthouse" || version != 1) {
			log("lighthouse: first time with this headset, it is measured as you play");
			return;
		}
		double x, y, z, sd;
		int i;
		while (in >> tag) {
			if (tag == "mount" && in >> x >> y >> z >> sd) {
				if (std::isfinite(x + y + z + sd) && norm(V3{x, y, z}) < 3 && sd > 0) {
					engine.set_mount(V3{x, y, z} * (1 / kDeg), std::hypot(sd, 0.1) / kDeg);
				}
			} else if (tag == "camera" && in >> i >> x >> y >> z >> sd) {
				if (i >= 0 && i < Engine::CAMERAS && std::isfinite(x + y + z + sd) &&
				    norm(V3{x, y, z}) < 3 && sd > 0) {
					engine.set_camera(i, V3{x, y, z} * (1 / kDeg), std::hypot(sd, 0.05) / kDeg);
				}
			} else if (tag == "station" && in >> tag >> x) {
				if (std::isfinite(x)) {
					engine.usual[tag] = x;
				}
			} else {
				break;
			}
		}
	}

	//! Only what held up for minutes, and only if it says more than what was known.
	void
	save()
	{
		const double sd = engine.mount_uncertainty() * kDeg;
		V3 mount;
		std::array<V3, Engine::CAMERAS> cameras;
		engine.split_turns(mount, cameras);
		if (state_path.empty() || engine.stats.explained < 0.7 || engine.stats.error_deg > 0.4 || sd > 0.3 ||
		    norm(mount) * kDeg > 3 || engine.offset.size() < 2) {
			return;
		}
		const std::string tmp = state_path + ".tmp";
		{
			std::ofstream out(tmp);
			const V3 m = mount * kDeg;
			out << "psvr2-lighthouse 1\nmount " << m.x << ' ' << m.y << ' ' << m.z << ' ' << sd << '\n';
			for (const auto &[id, at] : engine.offset) {
				out << "station " << id << ' ' << at << '\n';
			}
			// Last, as versions that don't know them stop reading here.
			for (int i = 0; i < Engine::CAMERAS; i++) {
				const V3 c = cameras[i] * kDeg;
				out << "camera " << i << ' ' << c.x << ' ' << c.y << ' ' << c.z << ' '
				    << engine.camera_uncertainty(i) * kDeg << '\n';
			}
			if (!out) {
				return;
			}
		}
		lhos::replace_file(tmp, state_path);
	}
};

} // namespace lhtiming
