// Copyright 2026, Block-Flock and contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Fits everything between the base stations and the headset's cameras to the sightings at once.
 *
 * @ingroup drv_psvr2
 */

#pragma once

#include "mathx.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <functional>
#include <string>
#include <vector>

namespace lighthouse_fit {

constexpr int CAMERAS = 4;
constexpr int MAX_STATIONS = 8;

//! A spot that may be a base station.
struct Sighting
{
	double t_s;
	int camera;
	V3 ray;       //!< In the camera.
	M3 head_R;    //!< Head to the headset's space.
	V3 head_p;    //!<
	V3 head_w;    //!< Turn rate in the headset's space, rad/s.
	V3 head_v;    //!< m/s.
	int station;  //!< Set by @ref associate, -1 for none.
	double angle; //!< Radians off it.
};

struct Mount
{
	M3 R;
	V3 t;
};

enum Param
{
	ALIGN_R = 0,   //!< Turn of the alignment about the middle of the head positions.
	ALIGN_T = 3,   //!< And its offset.
	MOUNT_R = 6,   //!< All cameras in the head.
	MOUNT_T = 9,   //!<
	DELAY = 12,    //!< Of the spots after the poses.
	CAMERA_R = 13, //!< Each camera on its own.
	STATION_T = CAMERA_R + 3 * CAMERAS,
	PARAMS = STATION_T + 3 * MAX_STATIONS,
};

using Params = std::array<double, PARAMS>;

inline M3
exp_so3(V3 w)
{
	const double th = norm(w);
	if (th < 1e-12) {
		return M3();
	}
	const V3 a = w * (std::sin(th / 2) / th);
	return ToM3(Quat{std::cos(th / 2), a.x, a.y, a.z});
}

struct Problem
{
	std::vector<Sighting> sightings;
	std::vector<V3> stations; //!< In the raw lighthouse space.
	Mount cameras[CAMERAS];   //!< Camera to head.
	M3 R;                     //!< The alignment to start from.
	V3 t;
	V3 middle;

	static V3
	at(const Params &p, int i)
	{
		return {p[i], p[i + 1], p[i + 2]};
	}

	V3
	station(const Params &p, int i) const
	{
		const V3 s = R * (stations[i] + at(p, STATION_T + 3 * i)) + t;
		return exp_so3(at(p, ALIGN_R)) * (s - middle) + middle + at(p, ALIGN_T);
	}

	//! Where the spot's light came from and through what point.
	void
	line(const Params &p, const Sighting &s, V3 &from, V3 &dir) const
	{
		const M3 H = exp_so3(s.head_w * -p[DELAY]) * s.head_R;
		const V3 hp = s.head_p - s.head_v * p[DELAY];
		const M3 M = exp_so3(at(p, MOUNT_R));
		const Mount &c = cameras[s.camera];
		from = hp + H * (M * c.t + at(p, MOUNT_T));
		dir = H * (M * (exp_so3(at(p, CAMERA_R + 3 * s.camera)) * (c.R * s.ray)));
	}

	void
	associate(const Params &p, double gate)
	{
		V3 where[MAX_STATIONS];
		for (size_t i = 0; i < stations.size(); i++) {
			where[i] = station(p, (int)i);
		}
		for (Sighting &s : sightings) {
			V3 from, dir;
			line(p, s, from, dir);
			s.station = -1;
			s.angle = gate;
			for (size_t i = 0; i < stations.size(); i++) {
				const V3 d = where[i] - from;
				const double a = std::atan2(norm(cross(dir, d)), dot(dir, d));
				if (a < s.angle) {
					s.angle = a;
					s.station = (int)i;
				}
			}
		}
	}

	//! Returns false if there is nothing to fit.
	bool
	fit(Params &p, const std::vector<std::pair<int, double>> &free, double first_gate)
	{
		const int n = (int)free.size();
		const double scale = 0.15 / kDeg;
		double gate = first_gate;

		for (int iteration = 0; iteration < 14; iteration++) {
			associate(p, gate);
			std::vector<double> A((size_t)(n * n), 0.0), b((size_t)n, 0.0);
			int used = 0;

			for (const Sighting &s : sightings) {
				if (s.station < 0) {
					continue;
				}
				used++;

				// Two directions across the line of sight.
				V3 from, dir;
				line(p, s, from, dir);
				V3 e1 = cross(dir, std::fabs(dir.y) < 0.9 ? V3{0, 1, 0} : V3{1, 0, 0});
				e1 = e1 * (1.0 / norm(e1));
				const V3 e2 = cross(dir, e1);
				const auto residual = [&](const Params &q, double out[2]) {
					V3 f, d;
					line(q, s, f, d);
					V3 to = station(q, s.station) - f;
					to = to * (1.0 / norm(to));
					out[0] = dot(to - d, e1);
					out[1] = dot(to - d, e2);
				};

				double r0[2];
				residual(p, r0);
				const double r2 = r0[0] * r0[0] + r0[1] * r0[1];
				const double weight = 1.0 / (1.0 + r2 / (scale * scale)) / (scale * scale);

				std::vector<double> J((size_t)(2 * n), 0.0);
				for (int i = 0; i < n; i++) {
					const int k = free[(size_t)i].first;
					if ((k >= CAMERA_R && k < STATION_T && (k - CAMERA_R) / 3 != s.camera) ||
					    (k >= STATION_T && (k - STATION_T) / 3 != s.station)) {
						continue;
					}
					Params q = p;
					q[(size_t)k] += 1e-5;
					double r1[2];
					residual(q, r1);
					J[(size_t)(2 * i)] = (r1[0] - r0[0]) / 1e-5;
					J[(size_t)(2 * i + 1)] = (r1[1] - r0[1]) / 1e-5;
				}
				for (int i = 0; i < n; i++) {
					const double *a = &J[(size_t)(2 * i)];
					b[(size_t)i] -= weight * (a[0] * r0[0] + a[1] * r0[1]);
					for (int j = 0; j < n; j++) {
						const double *c = &J[(size_t)(2 * j)];
						A[(size_t)(i * n + j)] += weight * (a[0] * c[0] + a[1] * c[1]);
					}
				}
			}
			if (used < 30) {
				return false;
			}

			// What each is expected to be keeps those that can't be told apart from running away.
			for (int i = 0; i < n; i++) {
				const double w = 1.0 / (free[(size_t)i].second * free[(size_t)i].second);
				// As if one sighting in ten were independent.
				A[(size_t)(i * n + i)] += 10.0 * w;
				b[(size_t)i] -= 10.0 * w * p[(size_t)free[(size_t)i].first];
			}

			// Gaussian elimination, the matrix is positive definite.
			for (int i = 0; i < n; i++) {
				const double pivot = A[(size_t)(i * n + i)];
				if (!(pivot > 0)) {
					return false;
				}
				for (int r = i + 1; r < n; r++) {
					const double f = A[(size_t)(r * n + i)] / pivot;
					for (int c = i; c < n; c++) {
						A[(size_t)(r * n + c)] -= f * A[(size_t)(i * n + c)];
					}
					b[(size_t)r] -= f * b[(size_t)i];
				}
			}
			for (int i = n; i-- > 0;) {
				for (int c = i + 1; c < n; c++) {
					b[(size_t)i] -= A[(size_t)(i * n + c)] * b[(size_t)c];
				}
				b[(size_t)i] /= A[(size_t)(i * n + i)];
				p[(size_t)free[(size_t)i].first] += b[(size_t)i];
			}
			gate = std::max(0.6 / kDeg, gate * 0.8);
		}
		return true;
	}

	double
	median(const std::function<bool(const Sighting &)> &which) const
	{
		std::vector<double> a;
		for (const Sighting &s : sightings) {
			if (s.station >= 0 && which(s)) {
				a.push_back(s.angle * kDeg);
			}
		}
		if (a.empty()) {
			return -1;
		}
		std::nth_element(a.begin(), a.begin() + (long)(a.size() / 2), a.end());
		return a[a.size() / 2];
	}
};

/*!
 * Fits with more and more left open, to see which of them explains the error. Says so with @p log.
 */
inline void
diagnose(Problem problem, const std::function<void(const std::string &)> &log)
{
	if (problem.sightings.empty() || problem.stations.empty() || problem.stations.size() > MAX_STATIONS) {
		return;
	}
	problem.middle = {};
	for (const Sighting &s : problem.sightings) {
		problem.middle += s.head_p * (1.0 / (double)problem.sightings.size());
	}

	const double deg = 1.0 / kDeg;
	using Free = std::vector<std::pair<int, double>>;
	const auto three = [](Free f, int first, double sigma) {
		for (int i = 0; i < 3; i++) {
			f.push_back({first + i, sigma});
		}
		return f;
	};
	const Free yaw = three({{ALIGN_R + 1, 10 * deg}}, ALIGN_T, 1.0);
	const Free all = three(three({}, ALIGN_R, 10 * deg), ALIGN_T, 1.0);
	const Free mount = three(all, MOUNT_R, 3 * deg);
	Free delay = all;
	delay.push_back({DELAY, 0.02});
	Free both = mount;
	both.push_back({DELAY, 0.02});
	Free each = three(both, MOUNT_T, 0.03);
	for (int i = 0; i < CAMERAS; i++) {
		each = three(each, CAMERA_R + 3 * i, 1 * deg);
	}
	Free stations = all;
	Free everything = each;
	for (int i = 0; i < (int)problem.stations.size(); i++) {
		stations = three(stations, STATION_T + 3 * i, 0.1);
		everything = three(everything, STATION_T + 3 * i, 0.1);
	}

	const std::pair<const char *, Free> models[] = {
	    {"as the solver has it", {}},
	    {"yaw and offset", yaw},
	    {"+ room tilt", all},
	    {"+ tilt, delay", delay},
	    {"+ tilt, station places", stations},
	    {"+ tilt, camera mount", mount},
	    {"+ tilt, mount, delay", both},
	    {"+ tilt, mount, delay, each camera", each},
	    {"everything", everything},
	};

	char buf[512];
	snprintf(buf, sizeof(buf), "fit of %zu spots, by what is left open:", problem.sightings.size());
	log(buf);
	for (const auto &[name, free] : models) {
		Params p = {};
		if (!free.empty() && !problem.fit(p, free, 3.0 / kDeg)) {
			log(std::string("  ") + name + ": failed");
			continue;
		}
		problem.associate(p, 1.5 / kDeg);
		int within[3] = {};
		for (const Sighting &s : problem.sightings) {
			for (int i = 0; i < 3 && s.station >= 0; i++) {
				within[i] += s.angle * kDeg < std::array<double, 3>{0.1, 0.25, 1.5}[(size_t)i];
			}
		}
		snprintf(buf, sizeof(buf), "  %-34s median %.3f deg, %d/%d/%d within 0.1/0.25/1.5", name,
		         problem.median([](const Sighting &) { return true; }), within[0], within[1], within[2]);
		std::string s = buf;
		const auto show = [&](const char *what, int at, double unit) {
			if (std::any_of(free.begin(), free.end(), [&](const auto &f) { return f.first == at; })) {
				snprintf(buf, sizeof(buf), "; %s %.2f %.2f %.2f", what, p[(size_t)at] * unit,
				         p[(size_t)at + 1] * unit, p[(size_t)at + 2] * unit);
				s += buf;
			}
		};
		show("turn deg", ALIGN_R, kDeg);
		show("offset cm", ALIGN_T, 100);
		show("mount deg", MOUNT_R, kDeg);
		show("mount cm", MOUNT_T, 100);
		if (std::any_of(free.begin(), free.end(), [](const auto &f) { return f.first == DELAY; })) {
			snprintf(buf, sizeof(buf), "; delay ms %.2f", p[DELAY] * 1000);
			s += buf;
		}
		for (int i = 0; i < CAMERAS; i++) {
			show(("cam" + std::to_string(i) + " deg").c_str(), CAMERA_R + 3 * i, kDeg);
		}
		for (int i = 0; i < (int)problem.stations.size(); i++) {
			show(("station" + std::to_string(i) + " cm").c_str(), STATION_T + 3 * i, 100);
		}
		s += "; median by camera";
		for (int i = 0; i < CAMERAS; i++) {
			snprintf(buf, sizeof(buf), " %.2f",
			         problem.median([i](const Sighting &x) { return x.camera == i; }));
			s += buf;
		}
		s += ", by station";
		for (int i = 0; i < (int)problem.stations.size(); i++) {
			snprintf(buf, sizeof(buf), " %.2f",
			         problem.median([i](const Sighting &x) { return x.station == i; }));
			s += buf;
		}
		log(s);
	}
}

} // namespace lighthouse_fit
