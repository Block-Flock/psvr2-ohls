// Copyright 2026, Block-Flock and contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Follows the drift of the PS VR2 headset's space against the base stations.
 *
 * QuestLHSync's solver averages over minutes, which suits a headset that hardly drifts. This one's space turns against
 * the room by a degree within a minute or two. So the solver finds the alignment, and this Kalman filter takes it from
 * there: a turn, a tilt and an offset, the tilt nearly constant.
 *
 * @ingroup drv_psvr2
 */

#pragma once

#include "mathx.h"
#include "psvr2_lighthouse_fit.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <map>
#include <iterator>
#include <set>
#include <vector>

namespace lighthouse_follow {

//! How far off a flash's direction is, mostly from the cameras' calibration, so the same for all of a burst.
constexpr double SPOT_DEG = 0.12;
//! Errors beyond this count less and less.
constexpr double ROBUST_DEG = 0.3;
//! Spots further from all stations are something else.
constexpr double GATE_DEG = 1.5;
//! Up to this far, those count against the fit. Rooms have many lights, but few right beside a station.
constexpr double AROUND_DEG = 6.0;

/*
 * A 2.0 station has no flash, only the two beams of its rotor, which the cameras see leave it some 1.2 cm apart. From a
 * metre away that is more than all other errors together. This is how far each is from the middle.
 */
constexpr double LASER_M = 0.006;
// What a headset's cameras can be off in the head, all together and each by itself. One was off by 1.4 degrees.
constexpr double MOUNT_DEG = 1.0;
constexpr double CAMERA_DEG = 0.4;

// How well the solver's fit is known.
constexpr double START_YAW_DEG = 1.5;
constexpr double START_TILT_DEG = 1.0;
constexpr double START_M = 0.08;

// Drift, per square root of a second.
constexpr double DRIFT_YAW_DEG = 0.05;
constexpr double DRIFT_TILT_DEG = 0.005;
constexpr double DRIFT_M = 0.002;

//! What the quality is taken from.
constexpr double QUALITY_S = 60.0;

/*
 * The surest sign of a 1.0 station: its 120 flashes a second drift through the exposures of the headset's 59.94 Hz
 * cameras, so it comes back every 8.5 seconds, give or take what the two clocks are off, and all stations by the same
 * period, as they are synced. Lamps that go in and out of view come at any time.
 */
constexpr double PERIOD_MIN_S = 7.6;
constexpr double PERIOD_MAX_S = 9.6;
constexpr double PERIOD_STEP_S = 0.02;
//! A burst can seem to start late, if the head turned to it.
constexpr double EARLY_S = 0.3;
constexpr double LATE_S = 1.0;
constexpr double RHYTHM_S = 120.0;

struct Quality
{
	int bursts = 0;       //!< One for each camera that saw a light around a station.
	int stations = 0;     //!< With at least three of those.
	double share = 0;     //!< Of the bursts that are close to a station.
	//! Of those, before the filter knew about them. For 2.0 stations as if their beams came from one place.
	double median_deg = 180;
	int times = 0;           //!< How often a station was seen, by any of the cameras.
	double rhythm = 0;       //!< Share of those that came when they should.
};

class Filter
{
public:
	bool
	started() const
	{
		return started_;
	}

	void
	stop()
	{
		started_ = false;
	}

	//! For 2.0 stations. Finds out how the cameras sit in the head too, which is kept when it starts again.
	void
	set_lasers(bool lasers)
	{
		if (lasers == lasers_) {
			return;
		}
		lasers_ = lasers;
		stop();
		for (auto &row : P_) {
			std::fill(std::begin(row), std::end(row), 0.0);
		}
		for (V3 &turn : camera_turn_) {
			turn = V3();
		}
		for (int i = POSE; i < STATES && lasers; i++) {
			for (int j = POSE; j < STATES; j++) {
				P_[i][j] = (i - j) % 3 != 0 ? 0 : std::pow(MOUNT_DEG / kDeg, 2);
			}
			P_[i][i] += std::pow(CAMERA_DEG / kDeg, 2);
		}
	}

	//! How much a camera is turned in the head besides what was known, a rotation vector.
	V3
	camera_turn(int camera) const
	{
		return camera_turn_[camera];
	}

	//! From raw lighthouse space to the headset's.
	void
	start(const M3 &R, V3 t, V3 middle, double t_s)
	{
		started_ = true;
		R_ = R;
		t_ = t;
		middle_ = middle;
		last_s_ = not_before_s_ = t_s;
		bursts_.clear();
		times_.clear();
		// What is known about the cameras stays.
		for (int i = 0; i < STATES; i++) {
			for (int j = 0; j < STATES; j++) {
				P_[i][j] = i < POSE || j < POSE ? 0.0 : P_[i][j];
			}
		}
		loosen(START_YAW_DEG, START_TILT_DEG, START_M);
	}

	//! The headset's space changed.
	void
	move(const M3 &turn, V3 offset, double t_s)
	{
		R_ = turn * R_;
		t_ = turn * t_ + offset;
		last_s_ = t_s;
		not_before_s_ = t_s;
		bursts_.clear();
		times_.clear();
		// The head moved meanwhile too.
		loosen(START_YAW_DEG, START_TILT_DEG, START_M);
	}

	// Raw chart L -> L' = A L + b. H-space perturbations about the same
	// physical pivot do not change; retain covariance and previous votes.
	void rebase(const M3&A,V3 b){
		if(!started_)return;
		R_=R_*T(A);t_=t_-R_*b;middle_=A*middle_+b;
	}

	const M3 &
	R() const
	{
		return R_;
	}

	V3
	t() const
	{
		return t_;
	}

	/*!
	 * A spot, as a ray in the headset's space.
	 *
	 * @param camera Which one saw it.
	 * @param head   The head in the headset's space.
	 * @param seen  In how many frames it was, all of which have much the same error.
	 * @param first Whether it is the first one of those.
	 */
	bool
	add(const std::vector<V3> &stations,
	    double t_s,
	    int camera,
	    const M3 &head,
	    V3 origin,
	    V3 dir,
	    double seen,
	    bool first)
	{
		if (!started_ || t_s < not_before_s_) {
			return false;
		}
		V3 in_head;
		if (lasers_) {
			in_head = lighthouse_fit::exp_so3(camera_turn_[camera]) * (T(head) * dir);
			dir = head * in_head;
		}
		if (t_s > last_s_) {
			const double dt = std::sqrt(t_s - last_s_);
			loosen(DRIFT_YAW_DEG * dt, DRIFT_TILT_DEG * dt, DRIFT_M * dt);
			last_s_ = t_s;
		}

		double best = AROUND_DEG / kDeg;
		int station = -1;
		V3 at;
		for (size_t i = 0; i < stations.size(); i++) {
			const V3 s = R_ * stations[i] + t_;
			const V3 w = s - origin;
			const double angle = std::atan2(norm(cross(w, dir)), dot(w, dir));
			if (angle < best) {
				best = angle;
				station = (int)i;
				at = s;
			}
		}
		if (station < 0) {
			return false;
		}
		const bool near = best < GATE_DEG / kDeg;
		// How much worse than a flash this is seen.
		const double worse =
		    lasers_ ? std::hypot(1.0, LASER_M / std::max(0.2, norm(at - origin)) * kDeg / SPOT_DEG) : 1.0;
		if (first) {
			bursts_.push_back({t_s, near ? station : -1, best * kDeg / worse});
			if (near) {
				add_time(station, t_s);
			}
		}
		if (!near) {
			return first;
		}

		const V3 w = at - origin;
		const double range = norm(w);
		if (range < 0.2) {
			return first;
		}
		const V3 u = w * (1.0 / range);
		const V3 pivot = R_ * middle_ + t_;
		V3 a = cross(u, std::fabs(u.y) < 0.9 ? V3{0, 1, 0} : V3{1, 0, 0});
		a = a * (1.0 / norm(a));
		const V3 b = cross(u, a);

		const double robust = 1.0 + std::pow(best * kDeg / (ROBUST_DEG * worse), 2);
		const double variance = std::pow(SPOT_DEG * worse / kDeg, 2) * std::max(1.0, seen) * robust;
		// One at a time, the second one's error with the first one's correction.
		const int states = lasers_ ? STATES : POSE;
		const int own = POSE + 3 * camera;
		double x[STATES] = {};
		for (const V3 &axis : {a, b}) {
			const V3 lever = cross(at - pivot, axis);
			double H[STATES] = {lever.x / range, lever.y / range, lever.z / range,
			                    axis.x / range,  axis.y / range,  axis.z / range};
			if (lasers_) {
				// The station is where it is, but the ray turns.
				const V3 turn = cross(T(head) * axis, in_head);
				H[own] = turn.x;
				H[own + 1] = turn.y;
				H[own + 2] = turn.z;
			}
			double PH[STATES] = {};
			double S = variance;
			double e = dot(axis, dir);
			for (int i = 0; i < states; i++) {
				for (int j = 0; j < states; j++) {
					PH[i] += P_[i][j] * H[j];
				}
				S += H[i] * PH[i];
				e -= H[i] * x[i];
			}
			for (int i = 0; i < states; i++) {
				x[i] += PH[i] / S * e;
				for (int j = 0; j < states; j++) {
					P_[i][j] -= PH[i] * PH[j] / S;
				}
			}
		}
		for (int i = POSE; i < states; i++) {
			V3 &turn = camera_turn_[(i - POSE) / 3];
			double *const axes[3] = {&turn.x, &turn.y, &turn.z};
			*axes[(i - POSE) % 3] += x[i];
		}
		const M3 dR = lighthouse_fit::exp_so3(V3{x[0], x[1], x[2]});
		t_ = dR * (t_ - pivot) + pivot + V3{x[3], x[4], x[5]};
		R_ = dR * R_;
		return first;
	}

	//! Translate current station-vector indices without assigning old votes to a new station.
	void
	remap(const std::vector<int> &indices)
	{
		std::map<int, std::deque<double>> kept;
		for (size_t i = 0; i < indices.size(); ++i) {
			auto it = times_.find((int)i);
			if (indices[i] >= 0 && it != times_.end()) { kept.emplace(indices[i], std::move(it->second)); }
		}
		times_.swap(kept);
		for (auto it = bursts_.begin(); it != bursts_.end();) {
			if (it->station < 0) { ++it; continue; } // originally a negative vote
			if ((size_t)it->station >= indices.size() || indices[it->station] < 0) {
				it = bursts_.erase(it);
			} else { it->station = indices[it->station]; ++it; }
		}
	}

	Quality
	quality(double now_s)
	{
		if (!started_) {
			return Quality{};
		}
		while (!bursts_.empty() && bursts_.front().t_s < now_s - QUALITY_S) {
			bursts_.pop_front();
		}
		Quality q;
		find_rhythm(now_s, q);
		std::vector<double> errors;
		std::vector<int> stations;
		for (const Burst &b : bursts_) {
			q.bursts++;
			if (b.station >= 0) {
				errors.push_back(b.deg);
				stations.push_back(b.station);
			}
		}
		if (errors.empty()) {
			return q;
		}
		for (int s : std::set<int>(stations.begin(), stations.end())) {
			q.stations += std::count(stations.begin(), stations.end(), s) >= 3;
		}
		q.share = (double)errors.size() / q.bursts;
		std::nth_element(errors.begin(), errors.begin() + (long)errors.size() / 2, errors.end());
		q.median_deg = errors[errors.size() / 2];
		return q;
	}

	// After a verified common chart transform, old physical votes remain
	// useful. Require newly captured support for EVERY serial independently
	// before relying on the preserved aggregate quality/rhythm.
	bool fresh_chart_verify(double now,double cut) const{
		std::array<std::vector<double>,3> errors;
		int count=0,near=0;
		for(const auto &b:bursts_){
			if(!(b.t_s>cut && b.t_s<=now && now-b.t_s<=12.))continue;
			++count;
			if(b.station>=0 && b.station<3){errors[b.station].push_back(b.deg);++near;}
		}
		if(count<3 || near<.80*count)return false;
		for(auto &e:errors){
			if(e.empty())return false;
			std::nth_element(e.begin(),e.begin()+e.size()/2,e.end());
			if(!(e[e.size()/2]>=0 && e[e.size()/2]<=.11))return false;
		}
		return true;
	}

	//! Three distinct station indices with fresh observations since an explicit proof cut.
	//! Only after quality() has trimmed the rolling window; no pre-cut votes.
	bool
	fresh_three(double now, double cut) const
	{
		int count[3]={};
		double latest[3]={-1e18,-1e18,-1e18};
		for(const auto &b:bursts_) {
			if(b.station<0 || b.station>=3 || !(b.t_s>cut && b.t_s<=now)) continue;
			++count[b.station];latest[b.station]=std::max(latest[b.station],b.t_s);
		}
		for(int i=0;i<3;++i) if(count[i]<3 || now-latest[i]>12.) return false;
		return true;
	}

	//! Standard deviations of the turn and the offset.
	double
	yaw_sd_deg() const
	{
		return std::sqrt(P_[1][1]) * kDeg;
	}

	double
	offset_sd_m() const
	{
		return std::sqrt(std::max({P_[3][3], P_[4][4], P_[5][5]}));
	}

private:
	struct Burst
	{
		double t_s;
		int station; //!< -1 if none was near.
		double deg;
	};

	bool started_ = false;
	M3 R_;
	V3 t_;
	V3 middle_; //!< Of the stations in their raw space, about which the turns are.
	// The turn, the offset, then the turn of each camera, which is used for 2.0 stations only.
	static constexpr int POSE = 6;
	static constexpr int STATES = POSE + 3 * lighthouse_fit::CAMERAS;
	double P_[STATES][STATES] = {};
	bool lasers_ = false;
	V3 camera_turn_[lighthouse_fit::CAMERAS];
	double last_s_ = 0;
	double not_before_s_ = -1e18;
	std::deque<Burst> bursts_;
	std::map<int, std::deque<double>> times_; //!< When each station was seen.

	void
	add_time(int station, double t_s)
	{
		std::deque<double> &times = times_[station];
		// The other cameras, or the same one after it lost the spot.
		if (times.empty() || t_s - times.back() > LATE_S + EARLY_S) {
			times.push_back(t_s);
		}
	}

	void
	find_rhythm(double now_s, Quality &q)
	{
		for (auto &[station, times] : times_) {
			while (!times.empty() && times.front() < now_s - RHYTHM_S) {
				times.pop_front();
			}
			q.times += (int)times.size();
		}
		int most = 0;
		for (double period = PERIOD_MIN_S; period < PERIOD_MAX_S && q.times > 0; period += PERIOD_STEP_S) {
			int all = 0;
			for (const auto &[station, times] : times_) {
				int best = 0;
				for (double start : times) {
					best = std::max(best, (int)std::count_if(times.begin(), times.end(), [&](double t) {
						                const double late = std::remainder(t - start, period);
						                return late > -EARLY_S && late < LATE_S;
					                }));
				}
				// A single one is always on time.
				all += best > 1 ? best : 0;
			}
			most = std::max(most, all);
		}
		q.rhythm = q.times > 0 ? (double)most / q.times : 0;
	}

	void
	loosen(double yaw_deg, double tilt_deg, double m)
	{
		const double sd[6] = {tilt_deg / kDeg, yaw_deg / kDeg, tilt_deg / kDeg, m, m, m};
		for (int i = 0; i < 6; i++) {
			P_[i][i] += sd[i] * sd[i];
		}
	}
};

} // namespace lighthouse_follow
