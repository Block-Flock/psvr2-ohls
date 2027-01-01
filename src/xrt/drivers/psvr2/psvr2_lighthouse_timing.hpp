// Copyright 2026, Block-Flock and contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Finds and keeps the lighthouse to headset alignment from when each 1.0 base station flashes.
 *
 * The headset's LED detector runs a little slower than the base stations' 120 Hz sync flash, so it sees a flash for
 * about a second every beat, about 8.5 s. Stations in one room flash a few hundred microseconds apart, which the beat
 * stretches to a quarter of a second or more. So when a flash is seen says which station it came from, and that does
 * not depend on where the headset thinks it is.
 *
 * Nothing in here is specific to a headset or a room: the beat, the order of the stations and the headset's own
 * mounting error are all found as it runs.
 *
 * @ingroup drv_psvr2
 */
#pragma once

#include "mathx.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <deque>
#include <map>
#include <set>
#include <string>
#include <vector>

namespace lhtiming {

constexpr double HALF_REV_US = 1e6 / 120.0;
//! What one flash covers besides the exposure: its own length and the spread of the detector.
constexpr double FLASH_US = 90;

struct Burst
{
	double t0, t1; //!< First and last frame it was in, headset clock.
	double share;  //!< Of the frames in between that had it.
	V3 o, d;       //!< Camera and direction to the light, headset space.
	M3 head;       //!< Head at the middle of it.
	double area = 1; //!< Largest it got, pixels.
	int camera = 0;  //!< That saw it.

	double
	mid() const
	{
		return (t0 + t1) / 2;
	}
};

struct Station
{
	V3 p;
	M3 R; //!< Looks along -z.
};
using Stations = std::map<std::string, Station>;

//! Headset = Ry(yaw) * Tilt * lighthouse + t
struct Solution
{
	double yaw = 0, tx = 0, tz = 0;
	V3 t;

	M3
	R() const
	{
		return Ry(yaw) * Tilt(tx, tz);
	}
	V3
	operator*(V3 v) const
	{
		return R() * v + t;
	}
	V3
	inv(V3 v) const
	{
		return T(R()) * (v - t);
	}
};

inline double
angle_deg(V3 a, V3 b)
{
	return std::atan2(norm(cross(a, b)), dot(a, b)) * kDeg;
}

inline double
turned_deg(const M3 &a, const M3 &b)
{
	return RotDeg(a * T(b));
}

inline M3
exp_so3(V3 v)
{
	const double a = norm(v);
	if (a < 1e-12) {
		return M3();
	}
	const V3 s = v * (std::sin(a / 2) / a);
	return ToM3(Quat{std::cos(a / 2), s.x, s.y, s.z});
}

template <int N> using Mat = std::array<std::array<double, N>, N>;

//! Inverts a symmetric positive matrix, false if it isn't one.
template <int N>
bool
invert(Mat<N> a, Mat<N> &out)
{
	for (int i = 0; i < N; i++) {
		for (int j = 0; j < N; j++) {
			out[i][j] = i == j;
		}
	}
	for (int c = 0; c < N; c++) {
		int best = c;
		for (int r = c + 1; r < N; r++) {
			if (std::fabs(a[r][c]) > std::fabs(a[best][c])) {
				best = r;
			}
		}
		if (!(std::fabs(a[best][c]) > 1e-9)) {
			return false;
		}
		std::swap(a[c], a[best]);
		std::swap(out[c], out[best]);
		const double k = 1 / a[c][c];
		for (int j = 0; j < N; j++) {
			a[c][j] *= k;
			out[c][j] *= k;
		}
		for (int r = 0; r < N; r++) {
			if (r == c) {
				continue;
			}
			const double f = a[r][c];
			for (int j = 0; j < N; j++) {
				a[r][j] -= f * a[c][j];
				out[r][j] -= f * out[c][j];
			}
		}
	}
	return true;
}

class Engine
{
public:
	enum class State
	{
		SEARCHING,
		LOCKED,
		RECOVERING, //!< Knows which station is which, not where the headset's space went.
	};

	struct Stats
	{
		int locks = 0, breaks = 0, kept = 0, lost = 0, renamed = 0, corrected = 0, recentred = 0;
		int flashes = 0, clutter = 0, reflections = 0;
		double error_deg = 0;   //!< Of recent flashes against the alignment before they changed it.
		double explained = 1;   //!< Share of recent flashes on the beat that were where they should be.
		double searching_s = 0; //!< How long the last lock took.
		double moved_error = -1; //!< Of the last flash if the head had just moved, else negative.
		const char *waiting = "for flashes";
	} stats;

	static constexpr int CAMERAS = 4;

	//! Exposure of the LED detector, which is what decides how long a flash is seen.
	double exposure_us = 1000;
	bool exposure_known = false; //!< Else it's learned from how long lights that keep the beat are seen.
	int unplaced = 0;            //!< Stations that flash but of which it isn't known where they are.
	int jumps = 0;               //!< Goes up when the alignment was moved along with the headset's space.

	State state = State::SEARCHING;
	Solution now;                             //!< Only means something once have is set.
	bool have = false;
	V3 mount;                                 //!< Found error of the cameras in the head, rotation vector.
	/*!
	 * What each camera is turned besides that. Headsets differ by up to a degree in it, which from one spot looks
	 * just like the hands being some centimetres off.
	 */
	std::array<V3, CAMERAS> camera_turn = {};
	double period = 0;                        //!< Beat, 0 if not known yet.
	std::map<std::string, double> offset;     //!< When in the beat each station flashes.

	double
	phase_start() const
	{
		return phase;
	}

	//! What was found of this headset before. @p sd is how far it might be off, rad.
	void
	set_mount(V3 v, double sd)
	{
		mount = v;
		mount_sd = std::clamp(sd, 0.02 / kDeg, MOUNT_SD);
	}

	//! The same of one camera.
	void
	set_camera(int i, V3 v, double sd)
	{
		camera_turn[i] = v;
		camera_sd[i] = std::clamp(sd, 0.02 / kDeg, CAMERA_SD);
	}

	double
	camera_uncertainty(int i) const
	{
		return camera_sd[i];
	}

	//! Forgets the alignment and everything measured. Only the stations stay.
	void
	start_over()
	{
		usual.clear();
		mount = {};
		mount_sd = MOUNT_SD;
		camera_turn = {};
		camera_sd.fill(CAMERA_SD);
		period = 0;
		lose(true);
	}

	double
	mount_uncertainty() const
	{
		return mount_sd;
	}

	//! Puts what all cameras have in common into the mount, which changes nothing else.
	void
	split_turns(V3 &shared, std::array<V3, CAMERAS> &own) const
	{
		V3 mean;
		for (const V3 &c : camera_turn) {
			mean += c * (1.0 / CAMERAS);
		}
		const std::array<V3, CAMERAS> all = camera_turn;
		shared = mount + mean;
		for (int i = 0; i < CAMERAS; i++) {
			own[i] = all[i] - mean;
		}
	}

	void
	set_stations(const Stations &next)
	{
		int common = 0, moved = 0;
		const Station *from = nullptr, *to = nullptr;
		for (const auto &[id, s] : next) {
			const auto old = stations.find(id);
			if (old == stations.end()) {
				continue;
			}
			common++;
			if (norm(old->second.p - s.p) > 0.05 || turned_deg(old->second.R, s.R) > 2) {
				moved++;
				from = &old->second;
				to = &s;
			}
		}
		const bool other = common == 0 && !stations.empty() && !next.empty();
		if (moved > 0) {
			// Openhouse may just have started to measure from somewhere else: then all moved as one.
			const M3 R = to->R * T(from->R);
			const V3 t = to->p - R * from->p;
			bool as_one = true;
			for (const auto &[id, s] : next) {
				const auto old = stations.find(id);
				as_one &= old == stations.end() || (norm(R * old->second.p + t - s.p) < 0.03 &&
				                                    turned_deg(R * old->second.R, s.R) < 1);
			}
			stations = next;
			if (as_one && common >= 2 && have) {
				const M3 full = now.R() * T(R);
				now.t = now.t - full * t;
				const Quat q = ToQuat(full);
				now.yaw = Wrap(2 * std::atan2(q.y, q.w));
				const M3 lean = Ry(-now.yaw) * full;
				now.tx = (lean.m[2][1] - lean.m[1][2]) / 2;
				now.tz = (lean.m[1][0] - lean.m[0][1]) / 2;
				tentative = false;
				against = 0;
				stats.recentred++;
				return;
			}
			// When they flash has nothing to do with where they are.
			lose(false);
			return;
		}
		stations = next;
		if (other) {
			lose(true);
		}
	}

	//! The station whose turn it is at this time, empty if none's or not known.
	std::string
	whose(double mid) const
	{
		const std::string *id = period > 0 ? name(mid, PHASE_TOL_S) : nullptr;
		return id != nullptr ? *id : "";
	}

	//! The order the stations flashed in last time. Only breaks ties, as stations can be set up anew.
	std::map<std::string, double> usual;

	/*!
	 * What speaks for the first of two stations, by name, flashing first, or against it if negative. Two stations
	 * across a room look nearly the same when swapped. Where the hands are tells, but only while they move, and
	 * stations don't change their order. So it's added up and kept.
	 */
	double first_leads = 0;

	//! The space the headset is in doesn't turn or slide over time, so there's little to follow.
	bool steady = false;

	//! The letters 1.0 stations show, in lower case. Of a pair b flashes first, the other one is A or c. Empty if
	//! not known.
	std::map<std::string, char> letters;

	void
	push_head(double t, V3 p)
	{
		if (heads.empty() || t - heads.back().first >= 0.05) {
			heads.push_back({t, p});
		}
		while (heads.back().first - heads.front().first > KEEP_S) {
			heads.pop_front();
		}
		clock = std::max(clock, t);
	}

	void
	push_device(uint32_t id, double t, V3 p)
	{
		auto &d = devices[id];
		if (d.empty() || t - d.back().first >= 0.2) {
			d.push_back({t, p});
		}
		while (d.back().first - d.front().first > KEEP_S) {
			d.pop_front();
		}
	}

	/*!
	 * The headset's space jumped, or its poses stopped for a while: directions from before can't be used with ones
	 * from after. The head didn't jump, so the alignment can go along until flashes say better.
	 */
	void
	push_break(double t, const Quat &qa, V3 pa, const Quat &qb, V3 pb, double gap)
	{
		stats.breaks++;
		broke = t;
		history.clear();
		tentative = false;
		against = 0;
		devices.clear();
		heads.clear();
		if (!have) {
			since = t;
			return;
		}
		if (state == State::LOCKED) {
			since = t;
		}
		state = State::RECOVERING;
		before = now;
		probation = probation_before = 0;
		const double moved = norm(pb - pa);
		// As far as a head gets in that time: it probably just moved while it wasn't watched.
		if (gap > 0.3 && moved < 0.2 + 0.5 * gap && QuatDeg(qa, qb) < 60) {
			return;
		}
		const V3 raw = now.inv(pa);
		const Quat turn = ToQuat(ToM3(qb) * T(ToM3(qa)));
		now.yaw = Wrap(now.yaw + 2 * std::atan2(turn.y, turn.w));
		now.t = pb - now.R() * raw;
		jumps++;
	}

	//! A light that came and went. In the order they ended.
	void
	push_burst(Burst b)
	{
		const double P0 = period > 0 ? period : NOMINAL_BEAT_S;
		const double lasted = b.t1 - b.t0;
		if (!exposure_known && state == State::SEARCHING) {
			learn_length(b, P0);
		}
		const double want = (exposure_us + FLASH_US) / HALF_REV_US * P0;
		if (since < 0) {
			since = b.t0;
		}
		if (b.t0 < broke || b.share < 0.9 || std::fabs(lasted - want) > 0.09 * want + 0.02) {
			return;
		}
		stats.flashes++;
		/*
		 * A flash seen in two directions at once is a reflection in one of them: windows, screens and glossy
		 * floors all do it. Stations don't flash at the same time, and the one seen directly is the brighter.
		 */
		for (auto it = history.begin(); it != history.end();) {
			if (std::fabs(it->mid() - b.mid()) < 0.09 && angle_deg(it->d, b.d) > 3) {
				if (it->area >= b.area) {
					stats.reflections++;
					return;
				}
				stats.reflections++;
				it = history.erase(it);
			} else {
				++it;
			}
		}
		history.push_back(b);
		while (history.size() > 240 || b.t1 - history.front().t1 > SEARCH_S) {
			history.pop_front();
		}
		if (state == State::LOCKED) {
			track(b);
			if (state == State::LOCKED && b.t1 - verified > 15) {
				verified = b.t1;
				verify(b.t1);
			}
		} else {
			if (state == State::RECOVERING && probe(b)) {
				return;
			}
			// A flash ends in all cameras at nearly the same time. One solve will do for them.
			if (history.size() < 40 || b.t1 - searched > 0.5) {
				searched = b.t1;
				search(b.t1);
			}
		}
	}

private:
	std::deque<Burst> any_length;
	std::map<int, int> lengths, off_beat;
	std::map<int, double> length_sum; //!< Of those in lengths, s.

	void
	learn_length(const Burst &b, double beat)
	{
		if (b.share < 0.9 || b.t1 - b.t0 < 0.25 || b.t0 < broke) {
			return;
		}
		// How many of each length came back one beat later in the same place.
		std::map<int, int> &count = lengths;
		while (!any_length.empty() && (any_length.size() > 500 || b.t1 - any_length.front().t1 > SEARCH_S)) {
			any_length.pop_front();
		}
		for (const Burst &x : any_length) {
			const double lx = x.t1 - x.t0, lb = b.t1 - b.t0;
			if (std::fabs(lx - lb) > 0.06 || angle_deg(x.d, b.d) > 5) {
				continue;
			}
			const int k = (int)std::round((lx + lb) / 2 * HALF_REV_US / beat / 100);
			const double beats = (b.mid() - x.mid()) / beat;
			if (std::fabs(beats - 1) < 0.06) {
				count[k]++;
				length_sum[k] += (lx + lb) / 2;
			}
			// Lights that blink on their own come back at any other time just as well.
			off_beat[k] += (beats > 0.3 && beats < 0.9) || (beats > 1.1 && beats < 1.7);
		}
		any_length.push_back(b);
		const auto near = [&](const std::map<int, int> &count, int k) {
			int n = 0;
			for (int i = k - 1; i <= k + 1; i++) {
				const auto it = count.find(i);
				n += it != count.end() ? it->second : 0;
			}
			return n;
		};
		int best = 0, most = 0;
		for (const auto &c : count) {
			if (near(count, c.first) > most) {
				most = near(count, c.first);
				best = c.first;
			}
		}
		const int mine = near(count, (int)std::round((exposure_us + FLASH_US) / 100));
		if (most >= 12 && most > 4 * std::max(mine, 1) && most > 2 * near(off_beat, best)) {
			// The bins are as wide as what's allowed around it, so it has to be the mean.
			double sum = 0;
			for (int i = best - 1; i <= best + 1; i++) {
				const auto it = length_sum.find(i);
				sum += it != length_sum.end() ? it->second : 0;
			}
			exposure_us = std::max(sum / most * HALF_REV_US / beat - FLASH_US, 50.0);
			const std::deque<Burst> again = any_length;
			any_length.clear();
			lengths.clear();
			length_sum.clear();
			off_beat.clear();
			history.clear();
			const double want = (exposure_us + FLASH_US) / HALF_REV_US * beat;
			for (const Burst &o : again) {
				if (std::fabs(o.t1 - o.t0 - want) <= 0.09 * want + 0.02 && b.t1 - o.t1 < SEARCH_S && o.t1 < b.t1) {
					history.push_back(o);
				}
			}
		}
	}

	static constexpr double NOMINAL_BEAT_S = 8.55;
	static constexpr double KEEP_S = 60;
	static constexpr double SEARCH_S = 60;
	static constexpr double MOUNT_SD = 1.0 / kDeg;
	//! Of each camera besides the mount.
	static constexpr double CAMERA_SD = 0.4 / kDeg;
	static constexpr double TILT_SD = 0.4 / kDeg;
	//! Yaw, t, tilt, mount, then the turn of each camera.
	static constexpr int STATES = 9 + 3 * CAMERAS;
	static constexpr double SIGMA = 0.2 / kDeg;
	//! How well openhouse knows where a station is, which matters more from close by.
	static constexpr double STATION_SD_M = 0.008;
	//! Views from places this close to each other share their errors.
	static constexpr double ALIKE_M = 0.12;
	static constexpr double YAW_GATE = 3.0; // deg
	static constexpr double T_GATE = 0.12;  // m
	static constexpr double PHASE_TOL_S = 0.08;

	using Path = std::deque<std::pair<double, V3>>;

	Stations stations;
	Path heads;
	std::map<uint32_t, Path> devices;
	std::deque<Burst> history;
	double clock = 0, broke = -1e18, since = -1;
	double mount_sd = MOUNT_SD;
	double loose = 0; //!< Grows while the search finds nothing.
	std::array<double, CAMERAS> camera_sd = {CAMERA_SD, CAMERA_SD, CAMERA_SD, CAMERA_SD};
	Mat<STATES> P{};
	double last_update = 0;
	double phase = 0; //!< A time the beat started.
	int probation = 0, probation_before = 0;
	Solution before; //!< Alignment before the last break.
	std::deque<double> errors;
	std::deque<bool> hits;
	std::deque<std::pair<double, std::string>> missed; //!< Since the last flash that was where it should be.
	std::deque<bool> names_agree;

	struct Answer
	{
		Solution s;
		double cost = 1e18, median = 0;
		int inliers = 0, used = 0, seen_stations = 0;
		double yaw_sd = 1, t_sd = 1;
		double period = 0, phase = 0;
		Mat<9> P{};
		std::map<std::string, double> offset;
		std::vector<int> members;
		std::map<std::string, std::vector<int>> by_station;
		int repeats = 0, most_beats = 0, fewest_beats = 0, astray = 0, beside = 0;
	};
	bool tentative = false;
	Answer candidate;
	double candidate_at = 0;
	double verified = 0, searched = -1e18;
	int against = 0;
	Answer rival;
	double learned = -1e18;

	/*!
	 * How far off flashes may be for the search. A well measured headset doesn't make the flashes themselves any
	 * better: some stations are seen worse than others. So a search that takes long gets the room a new headset has.
	 */
	double
	allowed_sd() const
	{
		return std::max(mount_sd, loose);
	}

	V3
	seen(const Burst &b, V3 m) const
	{
		return seen(b, m, camera_turn[b.camera]);
	}

	V3
	seen(const Burst &b, V3 m, V3 camera) const
	{
		return b.head * (exp_so3(m) * (exp_so3(camera) * (T(b.head) * b.d)));
	}

	void
	lose(bool names)
	{
		history.clear();
		tentative = false;
		errors.clear();
		hits.clear();
		missed.clear();
		names_agree.clear();
		if (names) {
			offset.clear();
			first_leads = 0;
		}
		since = clock;
		loose = 0;
		state = names || offset.size() < 2 ? State::SEARCHING : State::RECOVERING;
		probation = probation_before = 0;
		before = now;
		have = have && !names;
	}

	static double
	wrap(double x, double period)
	{
		return x - period * std::floor(x / period + 0.5);
	}

	//! The station that flashes at this time of the beat.
	const std::string *
	name(double mid, double tol, double *out_off = nullptr) const
	{
		const std::string *best = nullptr;
		for (const auto &[id, at] : offset) {
			const double off = wrap(mid - phase - at, period);
			if (std::fabs(off) < tol && stations.count(id) != 0) {
				tol = std::fabs(off);
				best = &id;
				if (out_off != nullptr) {
					*out_off = off;
				}
			}
		}
		return best;
	}

	// ---- Finding an alignment from nothing ----

	//! Beats that would make lights repeat from where they were.
	std::vector<double>
	periods() const
	{
		if (period > 0) {
			return {period};
		}
		std::vector<double> found;
		for (size_t i = 0; i < history.size(); i++) {
			for (size_t j = i + 1; j < history.size(); j++) {
				const Burst &a = history[i], &b = history[j];
				const double dt = b.mid() - a.mid();
				const double near = 4 + norm(b.o - a.o) / 2.0 * kDeg * 0.7;
				if (dt < 7 || dt > 32 || angle_deg(a.d, b.d) > near) {
					continue;
				}
				const double n = std::round(dt / NOMINAL_BEAT_S);
				if (std::fabs(dt / n - NOMINAL_BEAT_S) < 0.45) {
					found.push_back(dt / n);
				}
			}
		}
		std::vector<std::pair<int, double>> votes;
		for (double p : found) {
			int n = 0;
			double sum = 0;
			for (double q : found) {
				if (std::fabs(p - q) < 0.03) {
					n++;
					sum += q;
				}
			}
			votes.push_back({n, sum / n});
		}
		std::sort(votes.rbegin(), votes.rend());
		std::vector<double> ret;
		for (const auto &v : votes) {
			if (std::none_of(ret.begin(), ret.end(), [&](double r) { return std::fabs(r - v.second) < 0.03; })) {
				ret.push_back(v.second);
			}
			if (ret.size() == 3) {
				break;
			}
		}
		return ret;
	}

	struct Ray
	{
		V3 o, d, s;
		double w;
		double alone = 1; //!< Less for one of many from the same place, which are all off by the same.
	};

	static double
	loss(double e)
	{
		const double q = e / SIGMA;
		return std::min(q * q, 9.0);
	}

	static V3
	residual(const Solution &s, const Ray &r)
	{
		const V3 v = s * r.s - r.o;
		return v * (1 / norm(v)) - r.d;
	}

	//! Best yaw and offset with no idea of where to start.
	static bool
	coarse(const std::vector<Ray> &rays, bool two, std::vector<Solution> &out)
	{
		Mat<3> n{}, inv;
		std::vector<M3> W(rays.size());
		for (size_t i = 0; i < rays.size(); i++) {
			for (int a = 0; a < 3; a++) {
				for (int b = 0; b < 3; b++) {
					W[i].m[a][b] = ((a == b) - rays[i].d[a] * rays[i].d[b]) * rays[i].w;
					n[a][b] += W[i].m[a][b];
				}
			}
		}
		const double scale = n[0][0] + n[1][1] + n[2][2];
		if (!invert<3>(n, inv) || (inv[0][0] + inv[1][1] + inv[2][2]) * scale > 3e4) {
			return false;
		}
		// Enough to tell where it is, however many there are.
		const size_t skip = 1 + rays.size() / 40;
		constexpr int STEPS = 120;
		std::array<double, STEPS> costs;
		std::array<Solution, STEPS> all;
		for (int k = 0; k < STEPS; k++) {
			Solution s;
			s.yaw = k * 3 / kDeg;
			const M3 R = Ry(s.yaw);
			V3 b;
			for (size_t i = 0; i < rays.size(); i++) {
				b += W[i] * (rays[i].o - RyMul(R.m[0][0], R.m[0][2], rays[i].s));
			}
			for (int a = 0; a < 3; a++) {
				s.t[a] = inv[a][0] * b.x + inv[a][1] * b.y + inv[a][2] * b.z;
			}
			double cost = 0;
			for (size_t i = 0; i < rays.size(); i += skip) {
				const Ray &r = rays[i];
				const V3 v = RyMul(R.m[0][0], R.m[0][2], r.s) + s.t - r.o;
				cost += r.w * std::min(norm(v * (1 / norm(v)) - r.d), 0.15);
			}
			costs[k] = cost;
			all[k] = s;
		}
		const int best = (int)(std::min_element(costs.begin(), costs.end()) - costs.begin());
		out.assign(1, all[best]);
		// With two stations the right one isn't always the best at first, so the next dip gets a chance too.
		int next = -1;
		for (int k = 0; two && k < STEPS; k++) {
			const int apart = std::abs((k - best + STEPS + STEPS / 2) % STEPS - STEPS / 2);
			if (apart >= 10 && costs[k] <= costs[(k + 1) % STEPS] && costs[k] <= costs[(k + STEPS - 1) % STEPS] &&
			    (next < 0 || costs[k] < costs[next])) {
				next = k;
			}
		}
		if (next >= 0) {
			out.push_back(all[next]);
		}
		return true;
	}

	static bool
	refine(const std::vector<Ray> &rays, double soft, Solution &s, Mat<4> &C)
	{
		for (int it = 0; it < 12; it++) {
			Mat<4> H{};
			std::array<double, 4> g{};
			const M3 R = s.R();
			for (const Ray &r : rays) {
				const V3 q = R * r.s;
				const V3 v = q + s.t - r.o;
				const double L = norm(v);
				const V3 u = v * (1 / L);
				const V3 e = u - r.d;
				const double sd = std::hypot(SIGMA, STATION_SD_M / L);
				const double w = r.alone / (1 + dot(e, e) / (soft * soft)) / (sd * sd);
				const V3 cols[4] = {{q.z, 0, -q.x}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
				V3 J[4];
				for (int a = 0; a < 4; a++) {
					J[a] = (cols[a] - u * dot(u, cols[a])) * (1 / L);
				}
				for (int a = 0; a < 4; a++) {
					g[a] += w * dot(J[a], e);
					for (int b = 0; b < 4; b++) {
						H[a][b] += w * dot(J[a], J[b]);
					}
				}
			}
			for (int a = 0; a < 4; a++) {
				H[a][a] += 1e-2;
			}
			if (!invert<4>(H, C)) {
				return false;
			}
			double x[4] = {}, most = 0;
			for (int a = 0; a < 4; a++) {
				for (int b = 0; b < 4; b++) {
					x[a] -= C[a][b] * g[b];
				}
				most = std::max(most, std::fabs(x[a]));
			}
			s.yaw += x[0];
			s.t += V3{x[1], x[2], x[3]};
			if (!(most < 50)) {
				return false;
			}
			if (most < 1e-6) {
				break;
			}
		}
		return true;
	}

	static V3
	at(const Path &path, double t)
	{
		const auto it = std::lower_bound(path.begin(), path.end(), t,
		                                 [](const std::pair<double, V3> &a, double b) { return a.first < b; });
		return it == path.end() ? path.back().second : it->second;
	}

	/*!
	 * What is held or worn moves and is near the head. Zero if so or if there's nothing to go by.
	 */
	double
	body_penalty(const Solution &s) const
	{
		std::map<int64_t, double> nearest;
		for (const auto &[id, d] : devices) {
			for (size_t i = 5; i < d.size(); i++) {
				if (d[i].first < broke || norm(d[i].second - d[i - 5].second) < 0.05 ||
				    d[i].first - d[i - 5].first > 2 || heads.empty() || heads.front().first > d[i].first) {
					continue;
				}
				const double far = norm(s * d[i].second - at(heads, d[i].first));
				const auto [it, fresh] = nearest.emplace((int64_t)(d[i].first * 5), far);
				it->second = std::min(it->second, far);
			}
		}
		if (nearest.size() < 10) {
			return 0;
		}
		std::vector<double> v;
		for (const auto &n : nearest) {
			v.push_back(n.second);
		}
		std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
		const double m = v[v.size() / 2];
		return m < 0.85 ? 0 : m > 2.0 ? 1e6 : 100 * (m - 0.85);
	}

	//! The one of two stations that flashes first, and the other.
	bool
	order(const std::map<std::string, double> &at, double period, std::string &first, std::string &second) const
	{
		if (stations.size() != 2 || at.size() != 2) {
			return false;
		}
		const auto a = at.begin(), b = std::next(a);
		const bool ahead = wrap(b->second - a->second, period) > 0;
		first = ahead ? a->first : b->first;
		second = ahead ? b->first : a->first;
		return true;
	}

	void
	learn_order(const std::vector<Answer> &found, double period)
	{
		std::map<std::string, double> now_at;
		for (const Answer &a : found) {
			std::string first, second;
			if (a.inliers < 6 || a.inliers < 0.7 * a.used || a.fewest_beats < 2 ||
			    a.median > 0.35 + 0.5 * allowed_sd() * kDeg || !order(a.offset, period, first, second)) {
				continue;
			}
			const double far = std::min(body_penalty(a.s), 100.0);
			const auto [it, fresh] = now_at.emplace(first, far);
			it->second = std::min(it->second, far);
		}
		// Only side by side: how far hands seem to be also depends on how good the answers are.
		if (now_at.size() == 2 && std::fabs(clock - learned) > 2) {
			learned = clock;
			const double gap = now_at.rbegin()->second - now_at.begin()->second;
			first_leads = std::clamp(first_leads + std::clamp(gap, -40.0, 40.0), -200.0, 200.0);
		}
	}

	//! What speaks against stations flashing in this order. @p body is what the hands say right now.
	double
	order_cost(const std::map<std::string, double> &at, double period, double body) const
	{
		std::string first, second;
		if (!order(at, period, first, second)) {
			return 0;
		}
		double cost = std::max(0.0, (first < second ? -first_leads : first_leads) - body);
		const auto a = letters.find(first), b = letters.find(second);
		if (a != letters.end() && b != letters.end() && a->second != 'b' && b->second == 'b') {
			cost += 100;
		}
		return cost;
	}

	double
	unusual(const Answer &a, double period) const
	{
		for (const auto &[ia, oa] : a.offset) {
			for (const auto &[ib, ob] : a.offset) {
				const auto ua = usual.find(ia), ub = usual.find(ib);
				if (ia < ib && ua != usual.end() && ub != usual.end() &&
				    std::fabs(wrap((oa - ob) - (ua->second - ub->second), period)) > 0.12) {
					return 25;
				}
			}
		}
		return 0;
	}

	//! Flashes that share a time of the beat.
	struct Group
	{
		double at = 0;
		std::vector<int> members;
	};

	std::vector<Answer>
	answers(double t, double period, bool named)
	{
		std::vector<Answer> found;
		const int n = (int)history.size();
		std::set<std::vector<int>> tried;
		const size_t most = std::min<size_t>(stations.size() + unplaced, 4);
		const double unit = period / HALF_REV_US;
		const double soft = 0.4 / kDeg + 0.5 * allowed_sd();
		const double gate = 0.5 / kDeg + allowed_sd();

		std::vector<std::vector<Group>> layouts;
		if (named) {
			std::map<std::string, Group> by;
			for (int i = 0; i < n; i++) {
				if (const std::string *id = name(history[i].mid(), PHASE_TOL_S + 0.02)) {
					by[*id].members.push_back(i);
				}
			}
			std::vector<Group> groups;
			for (const auto &[id, at] : offset) {
				groups.push_back(by[id]);
				groups.back().at = at;
			}
			layouts.push_back(groups);
		} else {
			// Every flash may be the first station's.
			std::vector<std::pair<int, std::vector<Group>>> ranked;
			for (int a = std::max(0, n - 40); a < n; a++) {
				std::vector<std::pair<double, int>> in;
				for (int i = 0; i < n; i++) {
					const double f = wrap(history[i].mid() - history[a].mid(), period);
					if (f > -PHASE_TOL_S && f < 750 * unit + PHASE_TOL_S) {
						in.push_back({f, i});
					}
				}
				std::sort(in.begin(), in.end());
				std::vector<Group> all;
				double sum = 0;
				for (const auto &[f, i] : in) {
					if (all.empty() || f - all.back().at > 0.11) {
						all.push_back({f, {}});
						sum = 0;
					}
					sum += f;
					all.back().members.push_back(i);
					all.back().at = sum / all.back().members.size();
				}
				while (all.size() > most) {
					all.erase(std::min_element(all.begin() + 1, all.end(), [](const Group &x, const Group &y) {
						return x.members.size() < y.members.size();
					}));
				}
				std::vector<int> key;
				for (const Group &g : all) {
					key.insert(key.end(), g.members.begin(), g.members.end());
					key.push_back(-1);
				}
				if (all.size() >= 2 && tried.insert(key).second) {
					ranked.push_back({(int)key.size(), all});
				}
			}
			std::stable_sort(ranked.begin(), ranked.end(),
			                 [](const auto &a, const auto &b) { return a.first > b.first; });
			for (size_t i = 0; i < ranked.size() && i < 6; i++) {
				layouts.push_back(ranked[i].second);
			}
		}

		std::vector<std::string> ids;
		for (const auto &s : stations) {
			ids.push_back(s.first);
		}
		for (int i = 0; i < std::min(unplaced, 2) && !named; i++) {
			ids.push_back("");
		}
		for (const auto &groups : layouts) {
			std::vector<int> pick(ids.size());
			for (size_t i = 0; i < pick.size(); i++) {
				pick[i] = (int)i;
			}
			std::set<std::vector<int>> done;
			do {
				const std::vector<int> head(pick.begin(), pick.begin() + std::min(pick.size(), groups.size()));
				if (!named && !done.insert(head).second) {
					continue;
				}
				Answer a;
				std::vector<Ray> rays;
				size_t g = 0;
				auto known = offset.begin();
				bool usable = true;
				int beats = 0;
				for (; g < groups.size(); g++) {
					const std::string id = named ? (known++)->first : ids[head[g]];
					if (id.empty()) {
						continue;
					}
					const auto st = stations.find(id);
					if (st == stations.end()) {
						usable = false;
						break;
					}
					a.offset[id] = groups[g].at;
					a.by_station[id] = groups[g].members;
					for (int m : groups[g].members) {
						const Burst &b = history[m];
						rays.push_back({b.o, seen(b, mount), st->second.p,
						                1.0 / (double)groups[g].members.size()});
						int alike = 0;
						for (int m2 : groups[g].members) {
							alike += norm(history[m2].o - b.o) < ALIKE_M;
						}
						rays.back().alone = std::min(1.0, 2.0 / alike);
						a.members.push_back(m);
						beats++;
					}
				}
				std::vector<Solution> starts;
				if (!usable || rays.size() < 2 || !coarse(rays, groups.size() == 2, starts)) {
					continue;
				}
				const Answer shell = a;
				const int all_beats = beats;
				for (const Solution &start_at : starts) {
					Answer a = shell;
					a.s = start_at;
					beats = all_beats;
					Mat<4> C;
					if (!refine(rays, soft, a.s, C)) {
						continue;
					}
					std::vector<double> es;
					std::set<std::string> which;
					a.cost = 0;
					g = 0;
					size_t k = 0;
					known = offset.begin();
					bool behind = false;
					int strangers = 0;
					std::vector<int> good;
					for (; g < groups.size(); g++) {
						const std::string id = named ? (known++)->first : ids[head[g]];
						if (id.empty()) {
							a.cost += 4.0 * (double)groups[g].members.size();
							beats += (int)groups[g].members.size();
							strangers += (int)groups[g].members.size();
							continue;
						}
						const Station &st = stations.at(id);
						for (int m : groups[g].members) {
							const double e = norm(residual(a.s, rays[k]));
							a.cost += loss(e * SIGMA / (SIGMA + 0.3 * allowed_sd()));
							if (e < gate) {
								es.push_back(e);
								which.insert(id);
								good.push_back(m);
								const V3 l = T(st.R) * (a.s.inv(rays[k].o) - st.p);
								// Their sync flash covers more than their sweeps, but not what's behind.
								behind |= -l.z < 0.17 * norm(l);
							}
							k++;
						}
					}
					a.used = beats - strangers;
					a.inliers = (int)es.size();
					a.seen_stations = (int)which.size();
					if (es.empty() || behind) {
						continue;
					}
					// Flashes left out of a layout cost the same as ones that don't fit.
					a.cost += 9.0 * std::max(0, best_members(layouts) - beats);
					a.beside = strangers;
					std::nth_element(es.begin(), es.begin() + es.size() / 2, es.end());
					a.median = es[es.size() / 2] * kDeg;
					a.cost += body_penalty(a.s) + unusual(a, period);
					a.period = period;
					a.phase = named ? phase : history[groups[0].members[0]].mid() ;
					if (!named) {
						// The first group's middle is the start of the beat.
						double sum = 0;
						for (int m : groups[0].members) {
							sum += wrap(history[m].mid() - a.phase, period);
						}
						const double shift = groups[0].at;
						a.phase += sum / groups[0].members.size();
						for (auto &o : a.offset) {
							o.second -= shift;
						}
					}
					a.members = good;
					if (!on_beat(a, groups, rays, named) || !doubt(a)) {
						continue;
					}
					found.push_back(a);
				}
			} while (!named && std::next_permutation(pick.begin(), pick.end()));
		}
		if (!named) {
			learn_order(found, period);
			for (Answer &a : found) {
				a.cost += order_cost(a.offset, period, body_penalty(a.s));
			}
		}
		(void)t;
		return found;
	}

	/*!
	 * How far off an answer might be, counting that the spaces may lean a little against each other and the cameras
	 * may sit a little differently in the head. From one spot that can hide a lot.
	 */
	bool
	doubt(Answer &a) const
	{
		Mat<9> H{};
		H[4][4] = H[5][5] = 1 / (TILT_SD * TILT_SD);
		H[6][6] = H[7][7] = H[8][8] = 1 / (mount_sd * mount_sd);
		for (int i = 0; i < 4; i++) {
			H[i][i] = 1e-2;
		}
		const std::set<int> in(a.members.begin(), a.members.end());
		for (const auto &[id, members] : a.by_station) {
			const Station &st = stations.at(id);
			for (int m : members) {
				if (in.count(m) == 0) {
					continue;
				}
				const Burst &b = history[m];
				int alike = 0;
				for (int m2 : members) {
					alike += in.count(m2) != 0 && norm(history[m2].o - b.o) < ALIKE_M;
				}
				const double sd = std::hypot(SIGMA, STATION_SD_M / norm(a.s * st.p - b.o));
				const double w = std::min(1.0, 2.0 / alike) / (sd * sd);
				V3 J[9];
				derivatives(b, st, a.s, J);
				for (int i = 0; i < 9; i++) {
					for (int j = 0; j < 9; j++) {
						H[i][j] += w * dot(J[i], J[j]);
					}
				}
			}
		}
		if (!invert<9>(H, a.P)) {
			return false;
		}
		const V3 head = history.back().o;
		const V3 raw = a.s.inv(head);
		V3 D[6];
		for (int i = 0; i < 6; i++) {
			Solution x = a.s;
			V3 m;
			nudge(x, m, i, 1e-5);
			D[i] = (x * raw - head) * 1e5;
		}
		double var = 0;
		for (int k = 0; k < 3; k++) {
			for (int i = 0; i < 6; i++) {
				for (int j = 0; j < 6; j++) {
					var += D[i][k] * a.P[i][j] * D[j][k];
				}
			}
		}
		a.t_sd = std::sqrt(std::max(var, 0.0));
		a.yaw_sd = std::sqrt(a.P[0][0]) * kDeg;
		return true;
	}

	/*!
	 * A base station is only ever seen at its own time of the beat, and then nearly every time. Lamps and reflections
	 * that happen to line up are also seen at other times.
	 */
	bool
	on_beat(Answer &a, const std::vector<Group> &groups, const std::vector<Ray> &rays, bool named)
	{
		// Fit the beat to the flashes of the answer: middle = start + n * beat + station's.
		std::map<int, int> group_of;
		for (size_t g = 0; g < groups.size(); g++) {
			for (int m : groups[g].members) {
				group_of[m] = (int)g;
			}
		}
		std::map<int, std::array<double, 4>> sums; // n, sum k, sum t, count of beats
		double t0 = history[a.members[0]].mid();
		for (int m : a.members) {
			t0 = std::min(t0, history[m].mid());
		}
		std::map<int, std::set<int>> beats;
		std::vector<std::array<double, 3>> points;
		for (int m : a.members) {
			const int g = group_of[m];
			const double t = history[m].mid() - t0;
			const double k = std::round((t - (groups[g].at - groups[group_of[a.members[0]]].at)) / a.period);
			points.push_back({(double)g, k, t});
			beats[g].insert((int)k);
			auto &q = sums[g];
			q[0] += 1;
			q[1] += k;
			q[2] += t;
		}
		double kk = 1e-3, kt = 1e-3 * a.period;
		for (const auto &p : points) {
			const auto &q = sums[(int)p[0]];
			kk += (p[1] - q[1] / q[0]) * (p[1] - q[1] / q[0]);
			kt += (p[1] - q[1] / q[0]) * (p[2] - q[2] / q[0]);
		}
		const double fitted = kt / kk;
		double rms = 0;
		for (const auto &p : points) {
			const auto &q = sums[(int)p[0]];
			const double e = p[2] - q[2] / q[0] - fitted * (p[1] - q[1] / q[0]);
			rms += e * e;
		}
		rms = std::sqrt(rms / (double)points.size());
		if (rms > 0.05) {
			return false;
		}
		if (!named && period <= 0) {
			a.period = fitted;
		}
		a.repeats = 0;
		for (const auto &b : beats) {
			a.repeats += b.second.size() >= 2;
			a.most_beats = std::max(a.most_beats, (int)b.second.size());
		}
		a.fewest_beats = 1000;
		for (const auto &b : beats) {
			a.fewest_beats = std::min(a.fewest_beats, (int)b.second.size());
		}

		int astray = 0;
		for (const Burst &b : history) {
			for (const auto &[id, at] : a.offset) {
				const double off = wrap(b.mid() - a.phase - at, a.period);
				if (std::fabs(off) > 0.15 &&
				    angle_deg(a.s * stations.at(id).p - b.o, seen(b, mount)) < 1.0) {
					astray++;
				}
			}
		}
		a.astray = astray;
		a.cost += 5.0 * astray;
		(void)rays;
		return true;
	}

	static int
	best_members(const std::vector<std::vector<Group>> &layouts)
	{
		size_t most = 0;
		for (const auto &l : layouts) {
			size_t n = 0;
			for (const Group &g : l) {
				n += g.members.size();
			}
			most = std::max(most, n);
		}
		return (int)most;
	}

	//! How badly an alignment explains every flash in the part of the beat where stations flash.
	double
	score(const Solution &s, const std::map<std::string, double> &at, double start, double from, double to) const
	{
		double sum = 0;
		for (const Burst &b : history) {
			const double off = wrap(b.mid() - phase, period);
			if (off < from || off > to) {
				continue;
			}
			double cost = 9;
			for (const auto &[id, o] : at) {
				const auto st = stations.find(id);
				if (st == stations.end() || std::fabs(wrap(b.mid() - start - o, period)) > PHASE_TOL_S + 0.02) {
					continue;
				}
				const double e = norm(residual(s, Ray{b.o, seen(b, mount), st->second.p, 1}));
				cost = std::min(cost, loss(e * SIGMA / (SIGMA + 0.3 * allowed_sd())));
			}
			sum += cost;
		}
		return sum + body_penalty(s);
	}

	/*!
	 * Solves again from nothing while locked. A wrong start can look fine for as long as only the lights that led to
	 * it are seen, so it's replaced as soon as something else explains the flashes clearly better, twice.
	 */
	void
	verify(double t)
	{
		if (stations.size() < 2) {
			return;
		}
		std::vector<Answer> all = answers(t, period, false);
		std::sort(all.begin(), all.end(), [](const Answer &a, const Answer &b) { return a.cost < b.cost; });
		if (all.empty() || !good(all[0], false) || same(all[0].s, now, 0.12, 2.5)) {
			against = 0;
			return;
		}
		const Answer &best = all[0];
		// Seen from one spot, two stations always fit both ways round. As when the headset was put down.
		if (stations.size() == 2 && seen_from(best) < 0.25) {
			against = 0;
			return;
		}
		double from = 0, to = 0;
		for (const auto &o : offset) {
			from = std::min(from, o.second);
			to = std::max(to, o.second);
		}
		const double lead = wrap(best.phase - phase, period);
		for (const auto &o : best.offset) {
			from = std::min(from, lead + o.second);
			to = std::max(to, lead + o.second);
		}
		from -= PHASE_TOL_S;
		to += PHASE_TOL_S;
		const double mine = score(now, offset, phase, from, to) + order_cost(offset, period, body_penalty(now));
		const double theirs = score(best.s, best.offset, best.phase, from, to) +
		                      order_cost(best.offset, period, body_penalty(best.s));
		if (theirs + 25 > mine) {
			against = 0;
			return;
		}
		against = against > 0 && same(best.s, rival.s, 0.2, 4) ? against + 1 : 1;
		rival = best;
		if (against >= 2) {
			against = 0;
			stats.corrected++;
			const int locks = stats.locks;
			const double took = stats.searching_s;
			start(best, t);
			stats.locks = locks;
			stats.searching_s = took;
		}
	}

	//! How far apart the places are from where an answer's flashes were seen, in metres.
	double
	seen_from(const Answer &a) const
	{
		if (a.members.empty()) {
			return 0;
		}
		V3 low = history[a.members[0]].o, high = low;
		for (int m : a.members) {
			const V3 &o = history[m].o;
			low = {std::min(low.x, o.x), std::min(low.y, o.y), std::min(low.z, o.z)};
			high = {std::max(high.x, o.x), std::max(high.y, o.y), std::max(high.z, o.z)};
		}
		return norm(high - low);
	}

	bool
	same(const Solution &a, const Solution &b, double m, double deg) const
	{
		const V3 h = heads.empty() ? V3{} : heads.back().second;
		return std::fabs(Wrap(a.yaw - b.yaw)) * kDeg < deg && norm(a * b.inv(h) - h) < m;
	}

	//! Whether there's enough behind an answer to use it.
	bool
	good(const Answer &a, bool named)
	{
		const int need = named ? 3 : 4;
		if (a.seen_stations < 2 || a.inliers < need || a.inliers < 0.7 * a.used) {
			stats.waiting = "for more flashes";
			return false;
		}
		if (a.astray > 0.34 * a.inliers) {
			stats.waiting = "for flashes that stand out from other lights";
			return false;
		}
		// Any two lights that stay put fit any two stations, only their rhythm tells.
		if (!named && (a.repeats < 1 || (a.seen_stations == 2 && (a.fewest_beats < 2 || a.inliers < 6)))) {
			stats.waiting = "for the flashes to repeat";
			return false;
		}
		if (a.median > 0.35 + 0.5 * allowed_sd() * kDeg || a.yaw_sd > YAW_GATE || a.t_sd > T_GATE) {
			stats.waiting = "for a better view";
			return false;
		}
		return true;
	}

	void
	search(double t)
	{
		if (stations.size() < 2) {
			stats.waiting = "for two placed stations";
			return;
		}
		const bool named = state == State::RECOVERING && offset.size() >= 2 && t - since < 45;
		loose = MOUNT_SD * std::clamp((t - since - 8) / 12, 0.0, 1.0);
		std::vector<Answer> all;
		if (named) {
			all = answers(t, period, true);
		} else {
			for (double p : periods()) {
				const auto more = answers(t, p, false);
				all.insert(all.end(), more.begin(), more.end());
			}
		}
		if (all.empty()) {
			stats.waiting = "for two stations to flash";
			return;
		}
		std::sort(all.begin(), all.end(), [](const Answer &a, const Answer &b) { return a.cost < b.cost; });
		const Answer &best = all[0];

		if (!good(best, named)) {
			return;
		}
		// From one spot both ways round fit, so what was known before counts for more.
		if (state == State::RECOVERING && stations.size() == 2 && seen_from(best) < 0.25 &&
		    !same(best.s, now, 0.3, 10)) {
			stats.waiting = "for a view from somewhere else";
			tentative = false;
			return;
		}
		for (const Answer &a : all) {
			// Two stations fit the wrong way round nearly as well, but for how the spaces lean.
			const double margin = best.seen_stations == 2 ? 24 : 14;
			if (a.cost < best.cost + margin && !same(a.s, best.s, 0.15, 3)) {
				stats.waiting = "to tell two answers apart, look around or move";
				tentative = false;
				return;
			}
		}
		// A flash that had no part in the first answer has to agree with it.
		const bool agrees = tentative && t - candidate_at > 0.2 && same(best.s, candidate.s, 0.12, 2);
		if (!agrees) {
			if (!tentative || !same(best.s, candidate.s, 0.12, 2)) {
				tentative = true;
				candidate = best;
				candidate_at = t;
			}
			stats.waiting = "for one more flash to agree";
			return;
		}
		start(best, t);
	}

	void
	start(const Answer &a, double t)
	{
		tentative = false;
		against = 0;
		verified = t;
		stats.locks++;
		stats.searching_s = t - since;
		stats.waiting = "";
		state = State::LOCKED;
		loose = 0;
		now = a.s;
		have = true;
		period = a.period;
		phase = a.phase;
		offset = a.offset;
		errors.clear();
		hits.clear();
		missed.clear();
		names_agree.clear();
		beat_var[0][0] = 0.02 * 0.02;
		beat_var[1][1] = 0.01 * 0.01;
		beat_var[0][1] = beat_var[1][0] = 0;
		// The filter wants the latest beat, the answer has the oldest.
		phase += period * std::floor((t - phase) / period);
		split_turns(mount, camera_turn);
		P = {};
		for (int i = 0; i < STATES; i++) {
			for (int j = 0; j < STATES; j++) {
				P[i][j] = i < 9 && j < 9 ? a.P[i][j]
				          : i == j       ? camera_sd[(i - 9) / 3] * camera_sd[(i - 9) / 3]
				                         : 0;
			}
		}
		last_update = t;
	}

	// ---- Following it ----

	//! After a break: does the old alignment still say where the flashes are?
	bool
	probe(const Burst &b)
	{
		if (!have) {
			return false;
		}
		const std::string *id = name(b.mid(), PHASE_TOL_S);
		if (id == nullptr) {
			return false;
		}
		const V3 p = stations.at(*id).p, d = seen(b, mount);
		const double e = angle_deg(now * p - b.o, d), e_before = angle_deg(before * p - b.o, d);
		probation = e < 1.5 ? probation + 1 : e < 25 ? 0 : probation;
		probation_before = e_before < 1.5 ? probation_before + 1 : e_before < 25 ? 0 : probation_before;
		if (probation >= 2 || probation_before >= 2) {
			if (probation < 2) {
				now = before;
				jumps++;
			}
			state = State::LOCKED;
			stats.kept++;
			missed.clear();
			for (int i = 0; i < 4; i++) {
				const double sd = i == 0 ? 1.0 / kDeg : 0.05;
				P[i][i] += sd * sd;
			}
			for (const Burst &h : std::deque<Burst>(history)) {
				if (state == State::LOCKED) {
					track(h);
				}
			}
			return true;
		}
		return false;
	}

	void
	track(const Burst &b)
	{
		double off = 0;
		const std::string *id = name(b.mid(), PHASE_TOL_S + 0.03, &off);
		const V3 d = seen(b, mount);

		// Whichever station it points at, to notice if the order is another one.
		const std::string *by_place = nullptr;
		double near = 1.5;
		for (const auto &[sid, s] : stations) {
			const double e = angle_deg(now * s.p - b.o, d);
			if (e < near) {
				near = e;
				by_place = &sid;
			}
		}
		if (by_place != nullptr && id != nullptr) {
			push(names_agree, *by_place == *id, 12);
			if (names_agree.size() >= 8 && share(names_agree) < 0.4) {
				stats.renamed++;
				lose(true);
				return;
			}
		}
		if (id == nullptr) {
			// A station that wasn't there when this locked has its own time.
			if (by_place != nullptr && offset.count(*by_place) == 0 && near < 0.6) {
				late[*by_place].push_back(b.mid());
				learn_late(*by_place);
			} else {
				stats.clutter++;
			}
			return;
		}

		const Station &st = stations.at(*id);
		const double error = angle_deg(now * st.p - b.o, d);
#ifdef LHT_TRACE
		if (getenv("LHT")) printf("    %.1f %s err %.2f off %.3f dist %.2f yaw %.2f t %.3f %.3f %.3f tilt %.2f %.2f mount %.2f %.2f %.2f sdyaw %.2f head %.2f %.2f %.2f\n", b.t1, id->substr(9).c_str(), error, off, norm(now * st.p - b.o), now.yaw * kDeg, now.t.x, now.t.y, now.t.z, now.tx * kDeg, now.tz * kDeg, mount.x * kDeg, mount.y * kDeg, mount.z * kDeg, std::sqrt(P[0][0]) * kDeg, b.o.x, b.o.y, b.o.z);
#endif
		const double gate = 1.0 + 3 * expected_deg(b, st);
		stats.moved_error = -1;
		if (error < 8) {
			bool still = false;
			for (const Burst &h : history) {
				still |= h.t1 < b.t0 && norm(h.o - b.o) < 0.35;
			}
			stats.moved_error = still ? -1 : error;
		}
		if (error >= gate) {
			// Could be its reflection while the station itself is out of sight.
			if (missed.empty() || b.mid() - missed.back().first > 0.15) {
				missed.push_back({b.mid(), *id});
			}
			std::set<std::string> who;
			for (const auto &m : missed) {
				who.insert(m.second);
			}
			push(hits, false, 15);
			stats.explained = share(hits);
			if ((who.size() >= 2 && missed.size() >= 4) || missed.size() >= 12) {
				stats.lost++;
				lose(false);
			}
			return;
		}
		missed.clear();
		push(hits, true, 15);
		stats.explained = share(hits);
		errors.push_back(error);
		if (errors.size() > 21) {
			errors.pop_front();
		}
		std::vector<double> sorted(errors.begin(), errors.end());
		std::nth_element(sorted.begin(), sorted.begin() + sorted.size() / 2, sorted.end());
		stats.error_deg = sorted[sorted.size() / 2];

		follow_beat(b.mid(), *id);
		update(b, st);
	}

	//! Beat start and length, as the two clocks run apart a little differently while they warm up.
	double beat_var[2][2] = {};

	void
	follow_beat(double mid, const std::string &id)
	{
		const double n = std::round((mid - phase - offset[id]) / period);
		if (n > 0) {
			phase += n * period;
			auto &v = beat_var;
			v[0][0] += n * (v[0][1] + v[1][0]) + n * n * v[1][1] + n * 1e-5;
			v[0][1] += n * v[1][1];
			v[1][0] = v[0][1];
			v[1][1] += n * 1e-8;
		}
		const double e = mid - phase - offset[id];
		// Part of a flash can be cut off, which moves its middle.
		const double noise = 0.02 * 0.02 * (1 + e * e / (0.04 * 0.04));
		auto &v = beat_var;
		const double S = v[0][0] + noise;
		const double k0 = v[0][0] / S, k1 = v[1][0] / S;
		phase += k0 * e;
		period += k1 * e;
		const double v00 = v[0][0], v01 = v[0][1];
		v[0][0] -= k0 * v00;
		v[0][1] -= k0 * v01;
		v[1][1] -= k1 * v01;
		v[1][0] = v[0][1];
		offset[id] += 0.05 * std::clamp(e * (1 - k0), -0.04, 0.04);
	}

	//! How far off a flash might be if all is well, one standard deviation.
	double
	expected_deg(const Burst &b, const Station &st) const
	{
		const double near = STATION_SD_M / norm(now * st.p - b.o);
		double sum = 0;
		V3 J[STATES];
		all_derivatives(b, st, J);
		for (int k = 0; k < 3; k++) {
			for (int i = 0; i < STATES; i++) {
				for (int j = 0; j < STATES; j++) {
					sum += J[i][k] * P[i][j] * J[j][k];
				}
			}
		}
		return std::sqrt(std::max(sum, 0.0) + 2 * (SIGMA * SIGMA + near * near)) * kDeg;
	}

	V3
	predict(const Burst &b, const Station &st, const Solution &x, V3 m) const
	{
		const V3 v = x * st.p - b.o;
		return v * (1 / norm(v)) - seen(b, m);
	}

	void
	all_derivatives(const Burst &b, const Station &st, V3 J[STATES]) const
	{
		derivatives(b, st, now, J);
		const V3 d = seen(b, mount);
		for (int i = 9; i < STATES; i++) {
			J[i] = {};
			if ((i - 9) / 3 == b.camera) {
				const double h = 1e-5;
				V3 c = camera_turn[b.camera];
				c[(i - 9) % 3] += h;
				J[i] = (d - seen(b, mount, c)) * (1 / h);
			}
		}
	}

	void
	derivatives(const Burst &b, const Station &st, const Solution &s, V3 J[9]) const
	{
		const V3 e = predict(b, st, s, mount);
		for (int i = 0; i < 9; i++) {
			const double h = 1e-5;
			Solution x = s;
			V3 m = mount;
			nudge(x, m, i, h);
			J[i] = (predict(b, st, x, m) - e) * (1 / h);
		}
	}

	std::map<std::string, std::vector<double>> late;

	void
	learn_late(const std::string &id)
	{
		auto &v = late[id];
		if (v.size() < 3) {
			return;
		}
		const double a = wrap(v[v.size() - 1] - phase, period);
		bool agree = true;
		for (size_t i = v.size() - 3; i < v.size(); i++) {
			agree &= std::fabs(wrap(v[i] - phase - a, period)) < 0.1;
		}
		if (agree) {
			offset[id] = a;
			v.clear();
		}
	}

	static void
	push(std::deque<bool> &q, bool v, size_t most)
	{
		q.push_back(v);
		if (q.size() > most) {
			q.pop_front();
		}
	}

	static double
	share(const std::deque<bool> &q)
	{
		return (double)std::count(q.begin(), q.end(), true) / (double)std::max<size_t>(q.size(), 1);
	}

	//! One flash moves the alignment as far as it can be trusted to.
	void
	update(const Burst &b, const Station &st)
	{
		const double dt = std::clamp(b.t1 - last_update, 0.0, 120.0);
		last_update = std::max(last_update, b.t1);
		const double k = steady ? 0.3 : 1;
		const double q[9] = {k * 0.03 / kDeg,  k * 0.004,        k * 0.002, k * 0.004,
		                     k * 0.002 / kDeg, k * 0.002 / kDeg, 0,         0,         0};
		for (int i = 0; i < 9; i++) {
			P[i][i] += q[i] * q[i] * dt;
		}

		// The space turns about the head, not about where the headset was started.
		const V3 pivot = b.o;
		const double c = pivot.z - now.t.z, s = -(pivot.x - now.t.x);
		const double turn = q[0] * q[0] * dt;
		const double arm[4] = {0, -c, 0, -s};
		for (int i = 1; i < 4; i++) {
			P[0][i] += turn * arm[i];
			P[i][0] += turn * arm[i];
			for (int j = 1; j < 4; j++) {
				P[i][j] += turn * arm[i] * arm[j];
			}
		}

		const V3 e = predict(b, st, now, mount);
		V3 J[STATES];
		all_derivatives(b, st, J);
		// Two directions across the line of sight.
		const V3 d = seen(b, mount);
		V3 a = cross(d, std::fabs(d.y) < 0.9 ? V3{0, 1, 0} : V3{1, 0, 0});
		a = a * (1 / norm(a));
		const V3 across[2] = {a, cross(d, a)};
		const double near = STATION_SD_M / norm(now * st.p - b.o);
		int alike = 1;
		for (const Burst &h : history) {
			alike += h.t1 < b.t0 && norm(h.o - b.o) < ALIKE_M && angle_deg(h.d, b.d) < 4;
		}
		const double loose = (1 + dot(e, e) / (0.6 / kDeg * 0.6 / kDeg)) * std::max(1.0, alike / 2.0);
		for (const V3 &dir : across) {
			double H[STATES], PH[STATES], S = (SIGMA * SIGMA + near * near) * loose;
			for (int i = 0; i < STATES; i++) {
				H[i] = dot(J[i], dir);
			}
			for (int i = 0; i < STATES; i++) {
				PH[i] = 0;
				for (int j = 0; j < STATES; j++) {
					PH[i] += P[i][j] * H[j];
				}
			}
			for (int i = 0; i < STATES; i++) {
				S += H[i] * PH[i];
			}
			const double r = -dot(predict(b, st, now, mount), dir);
			for (int i = 0; i < STATES; i++) {
				if (i < 9) {
					nudge(now, mount, i, PH[i] / S * r);
				} else {
					camera_turn[(i - 9) / 3][(i - 9) % 3] += PH[i] / S * r;
				}
				for (int j = 0; j < STATES; j++) {
					P[i][j] -= PH[i] * PH[j] / S;
				}
			}
		}
		// The turn that all cameras share can be told from the lean of the spaces, its part in each can't.
		double shared = 0;
		std::array<double, CAMERAS> own = {};
		for (int axis = 0; axis < 3; axis++) {
			double w[STATES] = {};
			w[6 + axis] = 1;
			for (int c = 0; c < CAMERAS; c++) {
				w[9 + 3 * c + axis] = 1.0 / CAMERAS;
			}
			shared = std::max(shared, variance(w));
			for (int c = 0; c < CAMERAS; c++) {
				double v[STATES] = {};
				for (int o = 0; o < CAMERAS; o++) {
					v[9 + 3 * o + axis] = (o == c) - 1.0 / CAMERAS;
				}
				own[c] = std::max(own[c], variance(v));
			}
		}
		mount_sd = std::clamp(std::sqrt(shared), 0.02 / kDeg, MOUNT_SD);
		for (int c = 0; c < CAMERAS; c++) {
			camera_sd[c] = std::clamp(std::sqrt(own[c]), 0.02 / kDeg, CAMERA_SD);
		}
	}

	double
	variance(const double (&w)[STATES]) const
	{
		double sum = 0;
		for (int i = 0; i < STATES; i++) {
			for (int j = 0; w[i] != 0 && j < STATES; j++) {
				sum += w[i] * P[i][j] * w[j];
			}
		}
		return std::max(sum, 0.0);
	}

	static void
	nudge(Solution &s, V3 &m, int i, double by)
	{
		if (i == 0) {
			s.yaw = Wrap(s.yaw + by);
		} else if (i < 4) {
			s.t[i - 1] += by;
		} else if (i < 6) {
			(i == 4 ? s.tx : s.tz) += by;
		} else {
			m[i - 6] += by;
		}
	}
};

} // namespace lhtiming
