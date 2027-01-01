// Copyright 2026, Block-Flock and contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Keeps the lighthouse tracking space aligned to the PS VR2 headset's own.
 *
 * The LED detector's packet layout, the layout of the calibration block and the mount of camera 0 come from
 * PSVR2-DriverKit, https://github.com/mkooner/PSVR2-DriverKit (BSL-1.0). How openhouse's room is followed comes from
 * https://github.com/YusufOzmen01/QuestLHSync (MIT).
 *
 * @ingroup drv_psvr2
 */

#include "psvr2_lighthouse_sync.h"
#include "psvr2_lighthouse_marker.hpp"
#include "psvr2_lighthouse_bias.hpp"
#include "psvr2_lighthouse_bias_output.hpp"
#include "psvr2_lighthouse_health.hpp"
#include "psvr2_lighthouse_slew.hpp"
#include "psvr2_lighthouse_solver_lane.hpp"
#include <array>

#include "openhouse_room.h"
#include "psvr2_lighthouse_fit.hpp"
#include "psvr2_lighthouse_follow.hpp"
#include "psvr2_lighthouse_room_rebase.hpp"
#include "psvr2_lighthouse_survey_diag.hpp"
#include "psvr2_lighthouse_aligner.hpp"
#include "sync.h"

#include <time.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cinttypes>
#include <condition_variable>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <fstream>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <vector>


#define LS_DEBUG(ls, ...) U_LOG_IFL_D((ls)->log_level, __VA_ARGS__)
#define LS_INFO(ls, ...) U_LOG_IFL_I((ls)->log_level, __VA_ARGS__)
#define LS_WARN(ls, ...) U_LOG_IFL_W((ls)->log_level, __VA_ARGS__)

namespace {

constexpr int CAMERA_COUNT = 4;

// LED detector payload.
constexpr size_t LD_HEADER_SIZE = 0x40;
constexpr size_t LD_TIMESTAMP_OFFSET = 8;
constexpr size_t LD_MAX_LEDS = 256;
constexpr size_t LD_LED_SIZE = 0x24;
constexpr size_t LD_CAMERA_SIZE = 3 + LD_MAX_LEDS * LD_LED_SIZE + 1;
constexpr size_t LD_PAYLOAD_SIZE = LD_HEADER_SIZE + CAMERA_COUNT * LD_CAMERA_SIZE;
static_assert(LD_PAYLOAD_SIZE == 36944, "bad LD payload size");

/*
 * How the cameras sit on the head, other than the calibration block says: together, and each by itself. Fitted to a
 * recording of three 1.0 base stations with one headset, where it took the median error from 0.3 to 0.09 degrees.
 * Rotation vectors in degrees, all in the head's axes.
 *
 * PSVR2Toolkit adds 8 pixels to the detector's x coordinates instead of the turn about y. That is much the same for the
 * two cameras that are upright, but not for the two that are rolled.
 */
constexpr double HEAD_TURN_DEG[3] = {0.48, -1.40, -0.48};
constexpr double HEAD_SHIFT_M[3] = {-0.0165, 0.0039, 0.0};
constexpr double CAMERA_TURN_DEG[CAMERA_COUNT][3] = {
    {-0.11, -0.12, 0.00},
    {-0.17, 0.01, -0.12},
    {0.21, 0.11, 0.01},
    {0.08, 0.00, 0.11},
};
/*
 * Telling base stations from lamps. The cameras run at 59.94 Hz and a 1.0 base station at 60 Hz, so its flashes drift
 * through the exposure by about 17 us per frame: it is seen in every frame (or every second, third or fourth one, if
 * stations take turns) for about a second, then not at all for several. A 2.0 one is seen in single frames. Lamps stay
 * for longer, so frames are held back until it is known how long each of their spots stays.
 */
constexpr double MAX_BURST_S = 2.5;
//! A spot may be gone for this long and still be the same one.
constexpr double MAX_GAP_S = 0.075;
//! A spot may be this far from where it was last seen, as a direction in the room.
constexpr double MATCH_DEG = 1.5;

/*
 * Telling a 1.0 base station's flash from its lasers. The flash comes from a panel around the station's origin, but the
 * lasers from the rotors, some 2 to 5 cm off and moving. Up close single LEDs of the panel are spots of their own too.
 * While the flash is seen it is in every frame, but the lasers only in every second or third one, as stations take
 * turns.
 */
constexpr double FLASH_SHARE = 0.75;
constexpr uint32_t FLASH_FRAMES = 10;
//! A 2.0 station is never seen in more frames than this in a row, as its rotor is no match for the cameras.
constexpr uint32_t LASER_FRAMES = 3;
//! The solver gets the lasers too, a few cm don't matter to it, but only spots that are this big or a flash.
constexpr int SOLVER_AREA_PX = 110;
//! Windows and the like. A station would have to be within half a metre.
constexpr int MAX_AREA_PX = 3000;
//! Smaller spots this close to a bigger one belong to it.
constexpr double PANEL_DEG = 6.0;

//! Head poses this far apart or further are not interpolated between.
constexpr double MAX_POSE_GAP_S = 0.2;

//! Frames that wait for a head pose or for the solver, a few seconds of them. Beyond that the oldest are dropped.
constexpr size_t MAX_QUEUED_FRAMES = 600;

/*
 * The solver's first fits can be metres off, until enough of the room was seen: two stations look much the same from
 * the other side, and a lamp can stand in for one. Wrong ones rarely fit well for long. So a fit is used only after it
 * fit this well for this long, and the one before it is kept until then.
 */
constexpr double TRUST_MEDIAN_DEG = 0.16;
constexpr int TRUST_BURSTS = 8;
constexpr int TRUST_LASER_BURSTS = 30; //!< For 2.0 stations, which have no rhythm to go by.
constexpr double TRUST_SHARE = 0.55; //!< Of the bursts that are near a station.
constexpr int TRUST_TIMES = 5;
constexpr double TRUST_RHYTHM = 0.8;
constexpr double TRUST_YAW_SD_DEG = 0.6;
constexpr double TRUST_OFFSET_SD_M = 0.04;
constexpr double LOST_SHARE = 0.4;
constexpr double LOST_MEDIAN_DEG = 0.6;
constexpr double TRUST_FIRST_S = 1.5;
constexpr double TRUST_NEXT_S = 1.0;
//! Well placed stations that didn't move for this long will do, even if openhouse doesn't call its room settled.
constexpr double PROVISIONAL_STABLE_S = 3.0; // proposal only, tune against raw R/F/P replay

/*
 * The headset can start a new space while it runs, as when see-through is switched: its poses jump, or stop for a
 * second and go on elsewhere. Faster than this, or this far during a gap, was not the head.
 */
constexpr double JUMP_M = 0.1;
constexpr double JUMP_M_S = 3.0;
constexpr double JUMP_DEG = 5.0;
constexpr double JUMP_DEG_S = 500.0;
constexpr double JUMP_GAP_S = 0.5;
constexpr double RESEED_DEG = 2.0; // candidate identity only; never a trust criterion
constexpr double RESEED_DWELL_S = 0.5;
//! A bigger step than this is another fit, not a correction.
constexpr double TRUST_STEP_M = 0.25;

//! How fast the alignment follows, so corrections aren't seen.
constexpr double SLEW_M_S = 0.01;
constexpr double SLEW_DEG_S = 0.2;

constexpr double TICK_S = 0.05;
constexpr double STATIONS_S = 0.25;
constexpr double TRUST_S = 0.5;

uint32_t
read_u16(const uint8_t *p)
{
	return (uint32_t)p[0] | (uint32_t)p[1] << 8;
}

uint32_t
read_u32(const uint8_t *p)
{
	return read_u16(p) | read_u16(p + 2) << 16;
}

double
read_f32(const uint8_t *p)
{
	const uint32_t bits = read_u32(p);
	float ret;
	memcpy(&ret, &bits, sizeof(ret));
	return ret;
}

double
read_f64(const uint8_t *p)
{
	const uint64_t bits = (uint64_t)read_u32(p) | (uint64_t)read_u32(p + 4) << 32;
	double ret;
	memcpy(&ret, &bits, sizeof(ret));
	return ret;
}

double
monotonic_s()
{
	return lhos::monotonic_s();
}


/*
 *
 * Cameras
 *
 */

struct Camera
{
	double fx, fy, cx, cy;
	double p[20];
	M3 R; //!< Camera (OpenCV axes) to head.
	V3 t;

	/*!
	 * The lens: rational radial, tangential and thin prism terms, then a tilted sensor.
	 */
	void
	distort(double x, double y, double &out_x, double &out_y) const
	{
		const double r2 = x * x + y * y;
		const double num =
		    1.0 + r2 * (p[0] + r2 * (p[1] + r2 * (p[4] + r2 * (p[14] + r2 * (p[15] + r2 * p[16])))));
		const double den =
		    1.0 + r2 * (p[5] + r2 * (p[6] + r2 * (p[7] + r2 * (p[17] + r2 * (p[18] + r2 * p[19])))));
		const double radial = std::fabs(den) > 1e-9 ? num / den : 1.0;

		const double dx = radial * x + 2.0 * p[2] * x * y + p[3] * (r2 + 2.0 * x * x) + r2 * (p[8] + r2 * p[9]);
		const double dy =
		    radial * y + 2.0 * p[3] * x * y + p[2] * (r2 + 2.0 * y * y) + r2 * (p[10] + r2 * p[11]);

		const double ca = std::cos(p[12]);
		const double sa = std::sin(p[12]);
		const double cb = std::cos(p[13]);
		const double sb = std::sin(p[13]);

		const double rx = cb * dx + sb;
		const double rz = cb - sb * dx;
		const double vz = sa * dy + ca * rz;

		out_x = rx / vz;
		out_y = (ca * dy - sa * rz) / vz;
	}

	/*!
	 * Pixel to unit ray in the camera, by Newton's method.
	 */
	bool
	unproject(double u, double v, V3 &out_ray) const
	{
		const double step = 1e-5;
		const double tx = (u - cx) / fx;
		const double ty = (v - cy) / fy;
		double x = tx;
		double y = ty;

		for (int i = 0; i < 30; i++) {
			double x0, y0, x1, y1, x2, y2;
			distort(x, y, x0, y0);
			const double ex = tx - x0;
			const double ey = ty - y0;
			if (ex * ex + ey * ey < 1e-14) {
				const double n = 1.0 / std::sqrt(x * x + y * y + 1.0);
				out_ray = V3{x * n, y * n, n};
				return std::isfinite(n);
			}

			distort(x + step, y, x1, y1);
			distort(x, y + step, x2, y2);
			const double j00 = (x1 - x0) / step;
			const double j10 = (y1 - y0) / step;
			const double j01 = (x2 - x0) / step;
			const double j11 = (y2 - y0) / step;
			const double det = j00 * j11 - j01 * j10;
			if (!(std::fabs(det) > 1e-12)) {
				return false;
			}
			x += (j11 * ex - j01 * ey) / det;
			y += (j00 * ey - j10 * ex) / det;
		}

		return false;
	}

	/*!
	 * Unit ray to a pixel of the lens the solver is told about, which has the same focal length and centre but no
	 * distortion other than being equidistant. The solver does not know the headset's lens model.
	 */
	void
	project_equidistant(V3 ray, double &out_u, double &out_v) const
	{
		const double r = std::hypot(ray.x, ray.y);
		const double s = r > 1e-12 ? std::atan2(r, ray.z) / r : 1.0;
		out_u = fx * ray.x * s + cx;
		out_v = fy * ray.y * s + cy;
	}

	V3
	unproject_equidistant(double u, double v) const
	{
		const double x = (u - cx) / fx;
		const double y = (v - cy) / fy;
		const double th = std::hypot(x, y);
		const double k = th > 1e-12 ? std::sin(th) / th : 1.0;
		return V3{x * k, y * k, std::cos(th)};
	}
};

//! Reads a row-major rotation, false if it is not one.
bool
read_rotation(const uint8_t *data, M3 &out)
{
	for (int i = 0; i < 9; i++) {
		out.m[i / 3][i % 3] = read_f32(data + i * 4);
	}

	const M3 should_be_identity = out * T(out);
	for (int i = 0; i < 9; i++) {
		if (!(std::fabs(should_be_identity.m[i / 3][i % 3] - (i % 4 == 0 ? 1.0 : 0.0)) < 0.01)) {
			return false;
		}
	}

	return dot(cross(out.col(0), out.col(1)), out.col(2)) > 0.0;
}

bool
read_cameras(const uint8_t *data, size_t size, Camera out[CAMERA_COUNT])
{
	constexpr size_t CAMERAS = 0x18;
	constexpr size_t CAMERA_SIZE = 0xe4;
	constexpr size_t INTRINSICS = 8;
	constexpr size_t DISTORTION = INTRINSICS + 9 * 4;
	constexpr size_t RELATIONS = CAMERAS + CAMERA_COUNT * CAMERA_SIZE;
	constexpr size_t RELATION_SIZE = 52;
	constexpr size_t CAMERA_0_TO_HEAD = 0x6f0;
	// Camera pairs of the relations, each being point_second = R * point_first + t.
	constexpr uint8_t PAIRS[3][2] = {{0, 1}, {2, 3}, {2, 0}};

	if (size < CAMERA_0_TO_HEAD + 9 * 4 || memcmp(data, "SIE\x01", 4) != 0 || data[15] != CAMERA_COUNT ||
	    data[16] != 3) {
		return false;
	}

	for (int i = 0; i < CAMERA_COUNT; i++) {
		const uint8_t *d = data + CAMERAS + i * CAMERA_SIZE;
		if (d[0] != i || read_u16(d + 4) != 1016 || read_u16(d + 6) != 1016) {
			return false;
		}
		Camera &c = out[i];
		c.fx = read_f32(d + INTRINSICS + 0 * 4);
		c.cx = read_f32(d + INTRINSICS + 2 * 4);
		c.fy = read_f32(d + INTRINSICS + 4 * 4);
		c.cy = read_f32(d + INTRINSICS + 5 * 4);
		if (!(c.fx > 1.0) || !(c.fy > 1.0) || !std::isfinite(c.fx + c.fy + c.cx + c.cy)) {
			return false;
		}
		for (int j = 0; j < 20; j++) {
			c.p[j] = read_f64(d + DISTORTION + j * 8);
			if (!std::isfinite(c.p[j])) {
				return false;
			}
		}
	}

	M3 R[3];
	V3 t[3];
	for (int i = 0; i < 3; i++) {
		const uint8_t *d = data + RELATIONS + i * RELATION_SIZE;
		if (d[0] != PAIRS[i][0] || d[1] != PAIRS[i][1] || !read_rotation(d + 4, R[i])) {
			return false;
		}
		t[i] = V3{read_f32(d + 40), read_f32(d + 44), read_f32(d + 48)};
		if (!std::isfinite(t[i].x + t[i].y + t[i].z)) {
			return false;
		}
	}

	/*
	 * Camera 0 in the head. The block has its rotation, in OpenXR axes and relative to a frame that is pitched by
	 * 15 degrees, but not its position.
	 */
	M3 stored;
	if (!read_rotation(data + CAMERA_0_TO_HEAD, stored)) {
		return false;
	}
	M3 flip; // OpenCV axes to OpenXR ones.
	flip.m[1][1] = flip.m[2][2] = -1.0;
	const M3 head_cam0 = Tilt(-15.0 / kDeg, 0.0) * stored * flip;
	const V3 head_cam0_t = {-0.029, -0.016, -0.113};
	const auto turn = [](const double (&deg)[3]) {
		return lighthouse_fit::exp_so3(V3{deg[0], deg[1], deg[2]} * (1.0 / kDeg));
	};
	const M3 head_turn = turn(HEAD_TURN_DEG);
	const V3 head_shift = {HEAD_SHIFT_M[0], HEAD_SHIFT_M[1], HEAD_SHIFT_M[2]};

	// Every camera in camera 0.
	const M3 R1 = T(R[0]);
	const V3 t1 = -1.0 * (R1 * t[0]);
	const M3 R23 = T(R[1]);
	const V3 t23 = -1.0 * (R23 * t[1]);
	const M3 cam0_R[CAMERA_COUNT] = {M3(), R1, R[2], R[2] * R23};
	const V3 cam0_t[CAMERA_COUNT] = {V3(), t1, t[2], R[2] * t23 + t[2]};
	for (int i = 0; i < CAMERA_COUNT; i++) {
		out[i].R = head_turn * turn(CAMERA_TURN_DEG[i]) * head_cam0 * cam0_R[i];
		out[i].t = head_turn * (head_cam0 * cam0_t[i] + head_cam0_t) + head_shift;
	}

	return true;
}

//! The cameras as the solver reads them, with the lens of @ref Camera::project_equidistant.
std::string
cameras_to_json(const Camera cameras[CAMERA_COUNT])
{
	std::string s =
	    "{\"kind\":\"galaxy_xr_sensor\",\"Device\":{\"DeviceType\":\"PSVR2\"},\"GxrCameraCalibration\":[";
	char buf[512];
	for (int i = 0; i < CAMERA_COUNT; i++) {
		const Camera &c = cameras[i];
		snprintf(buf, sizeof(buf), "%s{\"Id\":\"%d\",\"ImageSize\":[1016,1016],\"DeviceFromCamera\":[",
		         i == 0 ? "" : ",", i);
		s += buf;
		for (int r = 0; r < 3; r++) {
			snprintf(buf, sizeof(buf), "%.9f,%.9f,%.9f,%.9f,", c.R.m[r][0], c.R.m[r][1], c.R.m[r][2],
			         c.t[r]);
			s += buf;
		}
		snprintf(buf, sizeof(buf),
		         "0,0,0,1],\"Projection\":{\"Model\":\"PinholeXY\",\"Coefficients\":[%.6f,%.6f,%.6f,%.6f]},"
		         "\"Distortion\":{\"Coefficients\":[0,0,0,0,0,0,0,0]}}",
		         c.fx, c.fy, c.cx, c.cy);
		s += buf;
	}
	return s + "]}";
}


/*
 *
 * Openhouse's room
 *
 */

using Stations = std::map<std::string, std::pair<V3, M3>>;

/*!
 * Reads the room openhouse publishes. It says more than the base station poses its driver reports: how well each is
 * placed, and whether the room was started over.
 */
class Room
{
public:
	Room(std::string name, std::string state_path, LogFn log)
	    : name(std::move(name)), state_path(std::move(state_path)), log(std::move(log))
	{}

	//! Replaces @p raw while openhouse runs, and tells the solver where the stations come from.
	//! Returns whether the room changed, see @ref last.
	template<class Solver>
	bool
	update(Solver &sync, Stations &raw, double now, bool &frame_break,bool persist=true,const std::function<bool(const Stations&,const Stations&,const lhchart::Move&)> &rebase={},const std::map<std::string,int>*chart_channels=nullptr)
	{
		hard_identity_break = false; verified_snapshot = false;
		openhouse_room room;
		const double host_now = monotonic_s();
		const bool live = read(room, host_now);
		diagnostic_valid=live;
		if(live)diagnostic_snapshot=room;
		if (!live && was_live && host_now >= last_beat && host_now - last_beat < 2.0) {
			// One missed seqlock snapshot is not a switch to another coordinate frame.
			raw = last_admitted;
			frame_break = false;
			sync.SetRoomSource(true, false, 1);
			allow_publish = false;
			return false;
		}
		if (live) { last_beat = room.beat; }
		allow_publish = !live;
		frame_break = seen_source && live != was_live;
		hard_identity_break = frame_break;
		seen_source = true;
		if (live != was_live) {
			was_live = live;
			log(live ? "using the base stations of openhouse's room"
			         : "using the lighthouse driver's base stations");
		}
		if (!live) {
			chart_snapshot={};chart_origin.clear();
			if (frame_break) { stable.clear(); anchors.clear(); }
			sync.SetRoomSource(false, true, 0);
			return false;
		}

		openhouse_room plain = room;
		plain.seq = 0;
		plain.pid = 0;
		plain.beat = 0;
		const bool changed = memcmp(&plain, &last, sizeof(last)) != 0;
		last = plain;

		/*
		 * Only well placed stations. One that openhouse is still learning moves, and its flashes would be
		 * matched to where it no longer is.
		 */
		Stations good;
		const int count = std::min(room.count, OPENHOUSE_ROOM_MAX_BASES);
		for (int i = 0; i < count; i++) {
			const openhouse_room_base &b = room.bases[i];
			const double qn = b.q[0]*b.q[0] + b.q[1]*b.q[1] + b.q[2]*b.q[2] + b.q[3]*b.q[3];
			if (!b.visible || !b.placed || !(b.sigma >= 0 && b.sigma <= 0.025) ||
			    !std::isfinite(b.p[0]+b.p[1]+b.p[2]) || !(qn > 0.9 && qn < 1.1) || !b.serial[0]) {
				continue;
			}
			const std::string serial(b.serial, strnlen(b.serial, sizeof(b.serial)));
			good[serial] = {V3{b.p[0], b.p[1], b.p[2]}, ToM3(Quat{b.q[0], b.q[1], b.q[2], b.q[3]})};
		}
		const bool settled = room.settled != 0 && room.epoch != 0;
		// Evaluate stations independently: a third waking must not reset the first two.
		// This only admits proposals; the existing optical trust thresholds still apply.
		const std::string new_id(room.room, strnlen(room.room, sizeof(room.room)));
		const bool restarted = publisher != 0 && (publisher != room.pid || room.epoch < room_epoch);
		if (frame_break || restarted || (!new_id.empty() && new_id != id)) { stable.clear(); }
		for (auto it = stable.begin(); it != stable.end();) {
			if (!good.count(it->first)) { it = stable.erase(it); } else { ++it; }
		}
		Stations admitted;
		for (const auto &[serial, pose] : good) {
			auto [it, inserted] = stable.emplace(serial, Stable{pose, now, now});
			auto &r = it->second;
			if (!inserted && (now < r.last || now - r.last > 1.0 ||
			    norm(pose.first - r.pose.first) > 0.01 ||
			    RotDeg(r.pose.second * T(pose.second)) > 0.3)) {
				r = {pose, now, now};
			}
			r.last = now;
			if (settled || now - r.since >= PROVISIONAL_STABLE_S) { admitted.emplace(serial, pose); }
		}
		const bool usable = admitted.size() >= 2;
		// Opt-in pre-latch chart classification happens BEFORE any new raw
		// positions are forwarded. Exact same serials, settled source identity.
		if(rebase){
			const bool complete=chart_channels && settled && room.count==3 && admitted.size()==3 &&
			  std::all_of(admitted.begin(),admitted.end(),[&](const auto&p){
			    auto i=chart_channels->find(p.first);return i!=chart_channels->end()&&i->second==0;
			  }) && new_id.size()>0 &&
			  room.pid>0 && room.epoch!=0 && host_now-room.beat<=.75;
			const uint32_t seq_delta=room.seq-chart_snapshot.seq;
			const bool identity=chart_snapshot.pid==room.pid && chart_snapshot.epoch==room.epoch &&
			  !memcmp(chart_snapshot.room,room.room,sizeof room.room);
			bool handled=false;
			if(complete && !chart_origin.empty() && identity && !frame_break && !restarted &&
			   last_admitted.size()==3 &&
			   ((seq_delta==0 && room.beat==chart_snapshot.beat) ||
			    (seq_delta>0 && seq_delta<0x80000000u && room.beat>chart_snapshot.beat && room.beat-chart_snapshot.beat<=1.))){
				if(lhchart::same(last_admitted,admitted,.00005,.002)){
					// Ignore only roundoff-scale changes, no repeated accumulation.
					admitted=last_admitted;handled=true;
				}else if(seq_delta>0 && seq_delta<0x80000000u && room.beat>chart_snapshot.beat &&
				         room.beat-chart_snapshot.beat<=1.){
					lhchart::Move move{},total{};
					if(lhchart::solve(last_admitted,admitted,move) && lhchart::solve(chart_origin,admitted,total) &&
					   lhchart::same(chart_origin,admitted,.10,1.5) && rebase(last_admitted,admitted,move)){
						anchors=admitted;handled=true;
						log("pre-latch common chart preserved: max residual "+std::to_string(move.pos)+" m / "+
						    std::to_string(move.deg)+" deg; cumulative "+std::to_string(total.turn)+" deg");
					}
				}
			}
			if(!handled && !chart_origin.empty()){
				frame_break=true;
				log("pre-latch chart rejected: identity/freshness/rigidity/native reference changed; resetting optical evidence");
				chart_origin.clear();chart_snapshot={};
			}
			if(complete){
				if(chart_origin.empty())chart_origin=admitted;
				chart_snapshot=room;
			}
		}else{chart_snapshot={};chart_origin.clear();}
		raw = usable ? admitted : Stations{};
		last_admitted = raw;
		allow_publish = usable;
		// Upstream's epoch also changes when a station wakes. Compare its serial and
		// pose against the last accepted geometry, not the membership count.
		int common = 0;
		bool raw_displaced = false;
		for (const auto &[serial, pose] : good) {
			const auto it = anchors.find(serial);
			if (it == anchors.end()) { continue; }
			++common;
			const double dp = norm(pose.first - it->second.first);
			const double dr = RotDeg(it->second.second * T(pose.second));
			if (dp > 0.03 || dr > 0.6) {
				raw_displaced = true;
				char dmsg[192];
				snprintf(dmsg, sizeof(dmsg), "Lighthouse sync: station %.32s moved: %.4f m, %.3f deg",
				         serial.c_str(), dp, dr);
				log(dmsg);
			}
		}
		const bool fresh_seq = !displaced_has_seq_ || room.seq != displaced_last_seq_;
		bool displaced = false;
		if (raw_displaced) {
			if (fresh_seq) {
				if (displaced_hits_ == 0) { displaced_since_ = now; }
				++displaced_hits_;
				displaced_last_seq_ = room.seq;
				displaced_has_seq_ = true;
				if (displaced_hits_ >= 3 && (now - displaced_since_) >= 0.5) {
					displaced = true;
					displaced_hits_ = 0;
				}
			}
		} else {
			displaced_hits_ = 0;
			displaced_has_seq_ = false;
		}
		if (id.empty()) {
			std::ifstream in(state_path);
			std::getline(in, id);
		}
		const bool different_room = !new_id.empty() && !id.empty() && new_id != id;
		hard_identity_break |= different_room || restarted || (usable && !anchors.empty() && common==0);
		verified_snapshot = usable && settled && !new_id.empty();
		publisher = room.pid;
		room_epoch = room.epoch;
		frame_break |= different_room || restarted || displaced ||
		               (usable && !anchors.empty() && common == 0);
		if (frame_break) {
			anchors.clear();
		}
		if (usable) {
			for (const auto &kv : admitted) { anchors.insert(kv); }
		}
		// Geometry breaks are delivered directly to InvalidateFrame, before the next Tick.
		sync.SetRoomSource(true, usable, 1);

		// Another room means other coordinates, so what was learned in the old one is wrong.
		if (new_id.empty() || new_id == id) {
			return changed;
		}
		if (!id.empty() && new_id != id) {
			log("openhouse's room was started over, so the alignment is too");
			sync.ForceRecalibrate();
			sync.ForceExpo(0.0);
		}
		id = new_id;
		if(persist)std::ofstream(state_path) << id << "\n";
		return changed;
	}

	//! The last room, without what changes on every beat.
	openhouse_room last = {};
	openhouse_room diagnostic_snapshot{};bool diagnostic_valid=false;
	bool allow_publish = false, hard_identity_break = false, verified_snapshot = false;

private:
	std::string name;
	std::string state_path;
	LogFn log;
	bool was_live = false;
	std::string id;
	struct Stable { std::pair<V3, M3> pose; double since, last; };
	std::map<std::string, Stable> stable;
	Stations anchors, last_admitted;
	openhouse_room chart_snapshot{};Stations chart_origin;
	double last_beat = -1e18;
	bool seen_source = false;
	int publisher = 0;
	uint64_t room_epoch = 0;
	int displaced_hits_ = 0;
	double displaced_since_ = 0.0;
	uint64_t displaced_last_seq_ = 0;
	bool displaced_has_seq_ = false;

	bool
	read(openhouse_room &out, double now) const
	{
		const bool ok = lhos::RoomMap(name).copy(out, 8);

		return ok && out.beat <= now && std::isfinite(out.beat) && out.magic == OPENHOUSE_ROOM_MAGIC && out.version == OPENHOUSE_ROOM_VERSION &&
		       out.beat != 0 && now - out.beat < 2.0 && lhos::process_alive(out.pid);
	}
};


/*
 *
 * Spots
 *
 */

struct Track
{
	V3 dir; //!< In the headset's space.
	double first_s;
	double last_s;
	uint32_t first_frame;
	uint32_t last_frame;
	uint32_t seen; //!< In this many frames.
	int area_px;   //!< The biggest it was.
	bool proof_seen = false; bool counted; bool bias_clean=true;  //!< The filter got its first spot.
	uint64_t late_epoch=0; bool late_clean=true, late_counted=false;

	bool
	is_steady() const
	{
		return last_s - first_s > MAX_BURST_S;
	}

	bool
	is_flash() const
	{
		const uint32_t frames = last_frame - first_frame + 1;
		return area_px <= MAX_AREA_PX && seen >= FLASH_FRAMES && seen >= FLASH_SHARE * frames;
	}
};

struct Spot
{
	double u, v;
	int area_px;
	std::shared_ptr<Track> track;
};

struct Frame4
{
	double t_s;
	double arrived=0;
	bool bias_eligible=false; // worker admission at LD receipt, before delayed release
	uint64_t late_epoch=0; // nonzero only on an independently eligible shadow capture
	bool late_ld_new=false;
	int64_t t_us;
	std::vector<Spot> spots[CAMERA_COUNT];
	M3 head_R;
	V3 head_p;
	V3 head_w;
	V3 head_v;
	double callback_s = 0, enqueued_s = 0, lock_request_s = 0, lock_acquired_s = 0;
};

struct HeadPose
{
	double t_s;
	Quat q;
	V3 p;
	double arrived=0;
	double callback_s = 0, lock_request_s = 0, lock_acquired_s = 0; // enqueue time is arrived for head records
};

// Worker-only, bounded aggregate; peaks reset at each report. No clock-domain subtraction.
struct StageTiming {
	double vts=0, cb=0, enq=0, consume=0, cb_ms=0, lock_ms=0, queue_ms=0;
	uint64_t count=0, reorder=0;
	double prior_vts=0, prior_cb=0, cb_gap_ms=0, device_gap_ms=0, dispatch_ms=0;
	bool have_prior=false;
	void observe(double capture, double entry, double queued, double consumed, double request, double acquired, double handle) {
		if (have_prior && capture>prior_vts) device_gap_ms=std::max(device_gap_ms,1000*(capture-prior_vts));
		if (prior_cb>0 && entry>prior_cb) cb_gap_ms=std::max(cb_gap_ms,1000*(entry-prior_cb));
		if (entry>0) prior_cb=entry;
		if (handle>=consumed) dispatch_ms=std::max(dispatch_ms,1000*(handle-consumed));
		if (have_prior && capture<=prior_vts) ++reorder;
		have_prior=true; prior_vts=capture;
		vts=capture; cb=entry; enq=queued; consume=consumed; ++count;
		if (request>0 && acquired>=request) lock_ms=std::max(lock_ms,1000*(acquired-request));
		if (entry>0 && queued>=entry) cb_ms=std::max(cb_ms,1000*(queued-entry));
		if (queued>0 && consumed>=queued) queue_ms=std::max(queue_ms,1000*(consumed-queued));
	}
	void clear_window() { count=reorder=0; cb_ms=lock_ms=queue_ms=cb_gap_ms=device_gap_ms=dispatch_ms=0; }
};

struct DevicePosition
{
	uint32_t device;
	double t_s;
	V3 p;
};

} // namespace


/*
 *
 * Main struct
 *
 */

struct psvr2_lighthouse_sync
{
	std::atomic<int> refs{1};
	u_logging_level log_level;

	// What was pushed and not yet handled.
	std::mutex in_mutex;
	FILE *recording = nullptr;
	uint64_t recorded_bytes = 0, record_max_bytes = 0;
	std::condition_variable in_cond;
	bool stop = false;
	bool have_cameras = false;
	bool new_cameras = false;
	Camera in_cameras[CAMERA_COUNT];
	std::vector<HeadPose> in_poses;
	std::deque<Frame4> in_frames;
	std::vector<DevicePosition> in_devices;
	std::map<uint32_t, double> device_last_s;
	Stations in_stations;
	std::map<std::string, char> in_letters;
	std::map<std::string, int> in_channels;
	std::map<std::string, bool> invalid_channel;
	std::map<std::string, xrt_pose> recorded_stations;
	std::map<std::string, uint32_t> recorded_channels;
	bool have_clock = false;
	int64_t host_minus_vts_ns = 0;
	lhmarker::Marker marker;
	double last_marker_wall=-1;
	bool marker_room_valid=false;

	enum class Phase { LOCKED, OCCLUDED, DRIFT_SUSPECT, REANCHOR_SLEW };
	const bool live_recovery=[]{
		const char* e=std::getenv("PSVR2_LH_RECOVERY");
		const char* opt=std::getenv("PSVR2_LH_BIAS_LIVE");
		return e && std::strcmp(e,"live")==0 && opt && std::strcmp(opt,"1")==0;
	}();
	const bool shadow_recovery=[]{
		const char* e=std::getenv("PSVR2_LH_RECOVERY");return e&&std::strcmp(e,"shadow")==0;
	}();
	// Relaxed interval counts. Callback updates acquire no additional lock.
	std::atomic<unsigned> stage_drop[PSVR2_LH_N_DROP]{};
	StageTiming head_stage{}, ld_stage{};
	double report_after=0, tick_peak_ms=0, process_peak_ms=0;
	double last_process_end=0, idle_peak_ms=0;
	uint64_t head_queue_drops_snapshot=0;
	double phase_max[4]{}; // input lock/drain, head/export, stations+optics, recovery
	uint64_t stage_ticks=0;
	void report_stage(double wall) {
		if (wall<report_after) return;
		report_after=wall+5.;
		auto report=[&](const char* stream, StageTiming& v) {
			LS_INFO(this,"LH P0 %s interval_n=%" PRIu64 " arrival_order_nonprogress=%" PRIu64
			        " last_device_s=%.6f last_host_cb/enq/consume_s=%.6f/%.6f/%.6f peak_cb_enq_ms=%.3f peak_mutex_wait_ms=%.3f peak_queue_ms=%.3f "
			        "peak_dequeue_handle_ms=%.3f accepted_peak_cb_gap_ms=%.3f accepted_peak_device_gap_ms=%.3f",
			        stream,v.count,v.reorder,v.vts,v.cb,v.enq,v.consume,v.cb_ms,v.lock_ms,v.queue_ms,v.dispatch_ms,v.cb_gap_ms,v.device_gap_ms);
			v.clear_window();
		};
		report("SL",head_stage); report("LD",ld_stage);
		unsigned drops[PSVR2_LH_N_DROP]{};
		for (int i=0;i<PSVR2_LH_N_DROP;++i) drops[i]=stage_drop[i].exchange(0,std::memory_order_relaxed);
		LS_INFO(this,"LH P0 drops sl_size=%u sl_sig=%u sl_empty=%u ld_size=%u ld_sig=%u ld_empty=%u "
		        "ld_no_imu=%u sl_bad_pose=%u ld_input_overrun=%u head_input_overrun_total=%" PRIu64 " ticks=%" PRIu64 " peak_Tick_ms=%.3f peak_process_ms=%.3f peak_worker_idle_ms=%.3f phase_input/head/optics/recovery_ms=%.3f/%.3f/%.3f/%.3f",
		        drops[0],drops[1],drops[2],drops[3],drops[4],drops[5],drops[6],drops[7],drops[8],
		        head_queue_drops_snapshot,stage_ticks,tick_peak_ms,process_peak_ms,idle_peak_ms,phase_max[0],phase_max[1],phase_max[2],phase_max[3]);
		stage_ticks=0; tick_peak_ms=process_peak_ms=idle_peak_ms=0.;
		for (auto &v : phase_max) v=0.;
	}
	lhhealth::Probe rp, worker_rp;
	// Optional metadata in existing recording only. Never read beyond RP header.
	const bool rp_trace=[] {auto p=std::getenv("PSVR2_LH_RP_TRACE");return p&&std::strcmp(p,"1")==0;}();
	struct RpLine {int64_t ns;size_t len;uint32_t a,b,n;bool shape;};
	std::array<RpLine,64> rp_queue{};
	unsigned rp_read=0,rp_pending=0,rp_accepted=0,rp_dropped=0,rp_reported=0;
	void trace_rp(size_t size,int64_t ns){ // called with in_mutex; USB callback never writes a file
		if(!rp_trace||!recording)return;
		if(rp_accepted>=50000 || rp_pending==rp_queue.size()){if(rp_dropped<UINT32_MAX)++rp_dropped;return;}
		rp_queue[(rp_read+rp_pending)%rp_queue.size()]={ns,size,rp.shape?rp.seq:0u,rp.shape?rp.vts:0u,rp.shape?rp.n:0u,rp.shape};
		++rp_accepted;++rp_pending;
	}
	void drain_rp(){ // worker only, same mutex as existing multi-part recording lines
		for(unsigned i=0;i<16&&rp_pending;i++){
			const auto &r=rp_queue[rp_read];
			record("#R19RP ns=%" PRId64 " len=%zu shape=%d off28=%u off2c=%u off30=%u\n",
			       r.ns,r.len,int(r.shape),r.a,r.b,r.n);
			rp_read=(rp_read+1)%rp_queue.size();--rp_pending;
		}
		if(rp_dropped && (!rp_reported || rp_dropped/4096>rp_reported/4096)){
			record("#R19RP_DROPPED cumulative=%u\n",rp_dropped);rp_reported=rp_dropped;
		}
	}
	lhhealth::Gate health_gate;
	// No established fw6 semantics for 0x28/0x2c. Shadow can measure without
	// trusting either. Live requires operator validation on this exact firmware.
	const bool rp_profile_verified=[]{
		const char *v=std::getenv("PSVR2_LH_RP_PROFILE");
		return v && std::strcmp(v,"fw6-validated")==0;
	}();
	bool geometry_ok=false;
	double ld_vts_prev=-1e20;
	double room_stamp=-1e20, head_stamp=-1e20, ld_stamp=-1e20, last_worker=-1e20;
	Stations survey; // Immutable raw room coordinates of the accepted bias baseline.
	Stations late_latch_raw, late_candidate;
	const bool survey_trace=[]{
		const char *v=std::getenv("PSVR2_LH_SURVEY_TRACE");
		return v&&std::strcmp(v,"1")==0;
	}();
	openhouse_room survey_latch_snapshot{};bool survey_latch_valid=false;
	std::map<std::string,int> survey_channels,survey_latch_channels;
	std::map<std::string,bool> survey_invalid,survey_latch_invalid;
	bool survey_channels_known=false,survey_latch_channels_known=false;
	double next_survey_diag=-1,next_quality_diag=-1;unsigned last_survey_mask=~0u;
	uint64_t survey_ingress=0,survey_votes=0,survey_candidate_resets=0;
	bool late_blocked=false;
	double late_cut=-1, late_good=-1, late_log=-1;
	lighthouse_follow::Filter late_filter;
	std::vector<V3> late_station_places;
	uint64_t late_epoch=0;
	double late_bad_since=-1, late_last_wall=-1, late_ld_seen=-1e20, late_ld_stamp=-1e20;
	lhhealth::Gate late_gate;
	uint64_t late_no_bracket=0, late_bad_gap=0, late_duplicates=0, late_pending_drops=0, late_head_queue_drops=0;
	char const *late_reason="waiting for first latch";
	Phase phase=Phase::LOCKED;
	lhbias::Estimator bias; // worker-only; no client, controller, or candidate-filter feedback
	lhbiasout::Lease output; // read/write under out_mutex; ignored by readers in shadow
	bool started=false, collecting=false;
	// The seed survey must describe LH1. Unknown/mixed channels do not certify it.
	bool lh1_survey=false;
	double proposal_until=-1, next_bias_log=0;
	uint64_t proposals=0,frames_seen=0,frames_eligible=0,tracks_submitted=0,tracks_vetoed=0;
	char const *last_reject="none";
	char const *hold_reason="waiting for verified first latch";
	std::mutex out_mutex;
	static xrt_pose to_xrt(lhmove::Show v) {
		xrt_pose p{};p.position={(float)v.t.x,(float)v.t.y,(float)v.t.z};
		p.orientation={(float)v.q.x,(float)v.q.y,(float)v.q.z,(float)v.q.w};return p;
	}
	// Caller owns out_mutex. Do not use cached alignment while a curve is active.
	xrt_pose displayed(double wall) const {return live_recovery && started?to_xrt(output.sample(wall)):alignment;}
	bool enabled() const {return (live_recovery || shadow_recovery) && freeze_after_lock;}
	void stop_recovery(double wall,Phase next){
		if(started && collecting){
			lhmove::Show frozen;
			{std::lock_guard<std::mutex> lock(out_mutex);output.freeze(wall);frozen=output.a;}
			bias.hold(now_s,{ToM3(frozen.q),frozen.t});
		}
		collecting=false;proposal_until=-1;phase=next;
	}
	bool recovery_health(double wall) {
		const auto &p=worker_rp;
		const unsigned mask=p.reasons(wall,head_stamp,ld_stamp,rp_profile_verified,live_recovery);
		// PROFILE is an operator interlock, not evidence of physical occlusion.
		const bool raw=health_gate.tick(wall,mask & ~lhhealth::CounterProfile);
		if(health_gate.should_log(wall)){
			LS_INFO(this,"LH health %s mode=%s profile=%s veto=0x%x interval=0x%x "
				"missing=%d shape_bad=%d clock_bad=%d count_bad=%d rp_stale=%d rp_warm=%d counters_bad=%d "
				"profile_required=%d head_stale=%d ld_stale=%d seq28=%u vts2c=%u n=%u broken=%d ds=%u dv=%u "
				"rp_age=%.3f head_age=%.3f ld_age=%.3f packets=%llu malformed=%llu dup=%llu reg=%llu",
				health_gate.occluded?"OCCLUDED":(raw?"READY":"HOLD"),live_recovery?"live":"shadow",
				rp_profile_verified?"validated":"unverified",mask,health_gate.seen_mask,
				!!(mask&lhhealth::NoRP),!!(mask&lhhealth::Shape),!!(mask&lhhealth::Clock),
				!!(mask&lhhealth::Count),!!(mask&lhhealth::RPAge),!!(mask&lhhealth::RPWarm),
				!!(mask&lhhealth::Counters),!!(mask&lhhealth::CounterProfile),!!(mask&lhhealth::HeadAge),
				!!(mask&lhhealth::LDAge),p.seq,p.vts,p.n,int(p.broken),p.ds,p.dv,
				lhhealth::age(wall,p.last),lhhealth::age(wall,head_stamp),lhhealth::age(wall,ld_stamp),
				(unsigned long long)p.packets,(unsigned long long)p.malformed,
				(unsigned long long)p.duplicates,(unsigned long long)p.regressions);
			health_gate.logged(wall);
		}
		return raw && !(mask&lhhealth::CounterProfile);
	}

	bool matches_survey(const Stations &raw) const {
		if(survey.size()!=3||raw.size()!=3||!room->verified_snapshot)return false;
		for(const auto &[s,pose]:survey){
			const auto i=raw.find(s);if(i==raw.end())return false;
			const double m=norm(pose.first-i->second.first),r=RotDeg(pose.second*T(i->second.second));
			if(!(m<=.005 && r<=.25))return false;
		}
		return true;
	}

	void update_recovery(double wall){
		if(!enabled() || !have_alignment)return;
		const bool healthy=recovery_health(wall);
		const bool room_ok=geometry_ok && wall>=room_stamp && wall-room_stamp<=.65 && room->allow_publish;
		const bool timeline=wall>=last_worker && wall-last_worker<=.30;
		if(!started || !healthy || !room_ok || !timeline || !cal_ok || only_lasers ||poses.empty()){
			hold_reason=!started?(shadow_recovery?late_reason:"first survey/lock not eligible"):!healthy?"health":!room_ok?"survey":!timeline?"worker gap":"missing camera pose";
			// A short gap in samples freezes display immediately. During evidence
			// collection alone, retain earlier clean bursts through a brief
			// age-only veto. Frames acquired during the veto are not admitted.
			const unsigned mask=worker_rp.reasons(wall,head_stamp,ld_stamp,rp_profile_verified,live_recovery);
			const unsigned soft=lhhealth::RPAge|lhhealth::HeadAge|lhhealth::LDAge;
			const bool short_gap=started && collecting && proposal_until<0 && !health_gate.occluded &&
			    room_ok && timeline && cal_ok && !only_lasers && !poses.empty() && mask && !(mask & ~soft);
			if(!short_gap)stop_recovery(wall,health_gate.occluded?Phase::OCCLUDED:Phase::LOCKED);
		}else{
			if(!collecting){bias.clear(now_s);collecting=true;}
			const auto rejected=bias.rejected_fits;
			if(bias.update(now_s)){
				++proposals;proposal_until=wall+8.5;
				LS_INFO(this,"LH bias %s accepted local target #%" PRIu64 " gen=%" PRIu64
				            " target_t=[%.5f %.5f %.5f] held_before_deg=%.4f held_after_deg=%.4f step_gain_deg=%.4f",live_recovery?"LIVE":"SHADOW",proposals,generation_seen,
				            bias.target().t.x,bias.target().t.y,bias.target().t.z,bias.held_before_deg,bias.held_after_deg,bias.applied_gain_deg);
			}
			if(bias.rejected_fits!=rejected)last_reject=bias.reason;
			if(bias.rejected_fits!=rejected && proposal_until>=0){stop_recovery(wall,Phase::LOCKED);hold_reason="certificate veto";}
			else if(proposal_until>=wall){
				auto t=bias.target();
				std::lock_guard<std::mutex> lock(out_mutex);
				auto show=output.sample(wall);
				auto hp=poses.back().p;
				output.advance(wall,{ToQuat(t.R),t.t},T(ToM3(show.q))*(hp-show.t));
				phase=Phase::REANCHOR_SLEW;hold_reason="following optical bias";
			}else if(proposal_until>=0){
				lhmove::Show frozen;
				{std::lock_guard<std::mutex> lock(out_mutex);output.freeze(wall);frozen=output.a;}
				const auto target=bias.target();
				// Never let future increments compound an expired, undelivered command.
				if(norm(target.t-frozen.t)>1e-6 || QuatDeg(frozen.q,ToQuat(target.R))>1e-5)
					bias.hold(now_s,{ToM3(frozen.q),frozen.t});
				proposal_until=-1;phase=Phase::LOCKED;hold_reason="proposal expired";
			}
			else hold_reason=bias.reason;
		}
		if(wall>=next_bias_log){
			next_bias_log=wall+5.;
			std::lock_guard<std::mutex> lock(out_mutex);
			const auto shown=started?output.sample(wall):lhmove::Show{};
			LS_INFO(this,"LH bias %s state=%s proposals=%" PRIu64 " shown_t=[%.5f %.5f %.5f] public_seq=%" PRIu64 " eligible_frames=%" PRIu64 "/%" PRIu64 " tracks_submitted=%" PRIu64 " tracks_vetoed=%" PRIu64 " groups=%d/%d/%d evidence_resets=%" PRIu64 " cert_rejects=%" PRIu64 " last_reject=%s",
			            live_recovery?"LIVE":"SHADOW",hold_reason,proposals,shown.t.x,shown.t.y,shown.t.z,accepted_seq,
			            frames_eligible,frames_seen,tracks_submitted,tracks_vetoed,bias.groups()[0],bias.groups()[1],bias.groups()[2],
			            bias.veto_epoch,bias.rejected_fits,last_reject);
		}
	}
	bool have_alignment = false;
	uint64_t accepted_gen = 0, accepted_seq = 0;
	const bool freeze_after_lock = [] {
		const char *v = std::getenv("PSVR2_LH_LOCK_FREEZE");
		return v == nullptr || std::strcmp(v, "0") != 0;
	}();
	xrt_pose alignment = XRT_POSE_IDENTITY;

	// The rest is only used by whoever does the work.
	Camera cameras[CAMERA_COUNT];
	bool cameras_ready = false;
	std::deque<HeadPose> poses;
	uint32_t tracked_frames = 0;
	std::deque<Frame4> untracked; //!< Waiting for their head pose.
	std::deque<Frame4> held;      //!< Waiting to see how long their spots stay.
	std::vector<std::shared_ptr<Track>> tracks[CAMERA_COUNT];
	unsigned frame_count = 0;
	double now_s = 0;
	double next_tick_s = 0;
	double next_stations_s = 0;
	double next_trust_s = 0;
	double next_status_s = 0;
	lighthouse_follow::Filter filter;
	bool trusted = false;
	double frame_since = -1e18;
	uint64_t generation_seen = 0;
	bool chart_pending=false,chart_body_blocked=false;double chart_cut=-1e18;
	const bool chart_opt=[]{
		const char *v=std::getenv("PSVR2_LH_COMMON_REBASE"),*level=std::getenv("PSVR2_LH_AUTO_LEVEL");
		return v&&std::strcmp(v,"1")==0&&(!level||std::strcmp(level,"0")==0);
	}();
	bool chart_mode()const{return chart_opt && shadow_recovery && freeze_after_lock && accepted_seq==0 && !have_alignment && !lane;}
	bool chart_rebase(const Stations&old,const Stations&next,const lhchart::Move &move){
		if(!chart_mode() || !lhchart::same(used_stations,old,1e-7,1e-5))return false;
		if(!sync->TryRawRebase(old,next))return false;
		filter.rebase(move.A,move.b);
		if(pending_fit)lhchart::transport(pending_R,pending_t,move);
		trusted=false;good_since_s=now_s;chart_cut=now_s;chart_pending=true;chart_body_blocked=true;
		return true;
	}
	// A replacement candidate must persist: Tick returns the same result between solver steps.
	bool pending_fit = false;
	M3 pending_R;
	V3 pending_t;
	double pending_since = 0, candidate_since = 0;
	double good_since_s = 0;

	//! For @ref psvr2_lighthouse_sync_params::diagnose.
	bool diagnose = false;
	std::deque<lighthouse_fit::Sighting> sightings;
	double next_diagnosis_s = 0;
	Stations used_stations;
	std::vector<V3> station_places;
	bool only_lasers = false;

	std::unique_ptr<Sync> sync;
	std::unique_ptr<Room> room;
	std::unique_ptr<lhsolver::Lane<Sync>> lane;
	bool async_terminal=false,async_attempted=false;
	uint64_t solver_tag=1,async_room_epoch=0,async_kept=0,async_rejected=0,async_faults=0;
	bool async_room_publish=false,async_room_verified=false;
	bool solver_source_ours=false,solver_source_settled=true;uint64_t solver_source_epoch=0;
	uint64_t force_intent=0;std::atomic<uint64_t> force_done{0};
	void queue_force(){
		const auto intent=force_intent;
		// Single solver owner checks a monotonic acknowledgement, so an in-flight
		// ForceRecalibrate is not repeated if reset re-queues the same intent.
		solver_call([this,intent](Sync&s){
			if(force_done.load(std::memory_order_acquire)<intent){
				s.ForceRecalibrate();s.ForceExpo(0.);
				force_done.store(intent,std::memory_order_release);
			}
		});
	}
	Stations async_room_anchor;
	double last_async_result=-1,async_report=-1,async_requested_device=-1e20;
	const bool async_opt_in=[] {
		const char *on=std::getenv("PSVR2_LH_ASYNC_SOLVER");
		const char *level=std::getenv("PSVR2_LH_AUTO_LEVEL");
		return on && std::strcmp(on,"1")==0 && (!level || std::strcmp(level,"0")==0);
	}();
	template<class Fn> void solver_call(Fn f){
		if(lane){if(!async_terminal)lane->push(std::move(f));}
		else f(*sync);
	}
	struct RoomPort {
		psvr2_lighthouse_sync& owner;
		void SetRoomSource(bool ours,bool settled,uint64_t epoch){
			owner.solver_source_ours=ours;owner.solver_source_settled=settled;owner.solver_source_epoch=epoch;
			owner.solver_call([=](Sync&s){s.SetRoomSource(ours,settled,epoch);});
		}
		void ForceRecalibrate(){
			if(owner.lane){++owner.force_intent;owner.queue_force();}
			else owner.sync->ForceRecalibrate();
		}
		void ForceExpo(double value){owner.solver_call([=](Sync&s){s.ForceExpo(value);});}
	};
	// Activation is a handover, never a second caller of Sync. Startup stays
	// synchronous; start the lane only after the first verified public latch.
	void maybe_async(){
		if(async_attempted || !async_opt_in || !shadow_recovery || !freeze_after_lock || !cal_ok)return;
		async_attempted=true;
		try{
			async_room_anchor=used_stations;async_room_epoch=room->last.epoch;
			async_room_publish=room->allow_publish;async_room_verified=room->verified_snapshot;
			auto next=std::make_unique<lhsolver::Lane<Sync>>(*sync);
			next->start();lane=std::move(next);
			LS_INFO(this,"LH async owner active (after first public latch)");
		}catch(...){LS_WARN(this,"LH async owner launch failed; synchronous path retained");}
	}
	void maybe_solver_fault(){
		if(!lane || async_terminal || !lane->fault())return;
		++async_faults;
		const bool fatal=lane->terminal();
		// A private software failure is not proof of a changed physical frame.
		// Keep the frozen public latch, permanently disable further private work.
		async_terminal=true;lane->reset(now_s);solver_locked=false;
		stop_recovery(monotonic_s(),Phase::LOCKED);late_reset();late_blocked=true;
		{std::lock_guard<std::mutex> l(out_mutex);started=false;}
		LS_WARN(this,"LH async owner %s; frozen public latch retained, restart experiment",
		        fatal?"terminal fault":"queue overflow");
	}

	std::thread thread;

	/*
	 * The flash timing method, which is used unless there are 2.0 base stations or PSVR2_LH_METHOD=old. What is
	 * above and below that has to do with solving, trusting, freezing and recovering is the old method's.
	 */
	std::unique_ptr<lhtiming::Aligner> aligner;
	std::vector<uint8_t> in_block;
	std::deque<Frame4> timing_frames;
	double timing_stations_s = -1e18;
	double channels_since_s = -1; //!< Since when the stations seem to be 2.0 ones, by the headset's clock.

	/*!
	 * Openhouse can take 1.0 stations for 2.0 ones, all on channel 1, until it has heard them for a while. Real ones
	 * have a channel each, and keep it.
	 */
	bool
	second_kind()
	{
		std::set<int> used;
		int count = 0;
		for (const auto &c : in_channels) {
			count += c.second > 0;
			used.insert(c.second);
		}
		if (count == 0 || (count > 1 && used.size() == 1)) {
			channels_since_s = -1;
			return false;
		}
		if (channels_since_s < 0 || now_s < channels_since_s) {
			channels_since_s = now_s;
		}
		return now_s - channels_since_s > 20;
	}

	//! False if this is for the old method to do.
	bool
	process_timing()
	{
		if (aligner == nullptr) {
			return false;
		}
		std::vector<HeadPose> new_poses;
		std::deque<Frame4> new_frames;
		std::vector<DevicePosition> new_devices;
		std::vector<uint8_t> block;
		Stations reported;
		{
			std::lock_guard<std::mutex> lock(in_mutex);
			if (second_kind()) {
				LS_INFO(this, "lighthouse: 2.0 base stations, using the old method for them");
				aligner.reset();
				return false;
			}
			new_poses.swap(in_poses);
			new_frames.swap(in_frames);
			new_devices.swap(in_devices);
			reported = in_stations;
			aligner->engine.letters = in_letters;
			if (new_cameras) {
				new_cameras = false;
				std::copy(std::begin(in_cameras), std::end(in_cameras), std::begin(cameras));
				cameras_ready = true;
				block = in_block;
			}
		}
		if (over.exchange(false)) {
			aligner->start_over();
		}
		const double wall = monotonic_s();
		if (!block.empty()) {
			M3 R[CAMERA_COUNT];
			V3 t[CAMERA_COUNT];
			for (int i = 0; i < CAMERA_COUNT; i++) {
				R[i] = cameras[i].R;
				t[i] = cameras[i].t;
			}
			aligner->set_cameras(R, t, block.data(), block.size());
		}
		if (wall - timing_stations_s >= STATIONS_S || only_manual) {
			timing_stations_s = wall;
			lhtiming::Stations st;
			for (const auto &[id, pose] : reported) {
				st[id] = {pose.first, pose.second};
			}
			aligner->update_stations(st, wall);
		}
		for (const DevicePosition &d : new_devices) {
			aligner->push_device(d.device, d.t_s, d.p);
		}
		// Frames between poses, in the order it all happened.
		for (Frame4 &f : new_frames) {
			timing_frames.push_back(std::move(f));
		}
		const auto take = [&] {
			while (!timing_frames.empty() && cameras_ready) {
				std::vector<lhtiming::Aligner::Light> lights[CAMERA_COUNT];
				const Frame4 &f = timing_frames.front();
				for (int c = 0; c < CAMERA_COUNT; c++) {
					for (const Spot &s : f.spots[c]) {
						V3 ray;
						if (cameras[c].unproject(s.u, s.v, ray)) {
							lights[c].push_back({ray, (double)s.area_px});
						}
					}
				}
				if (!aligner->push_frame(f.t_s, lights)) {
					break;
				}
				timing_frames.pop_front();
			}
		};
		for (const HeadPose &p : new_poses) {
			aligner->push_head(p.t_s, p.q, p.p);
			poses.push_back(p);
			now_s = p.t_s;
			head_stamp = p.arrived;
			if (!timing_frames.empty() && timing_frames.front().t_s <= p.t_s) {
				take();
			}
		}
		while (timing_frames.size() > MAX_QUEUED_FRAMES) {
			timing_frames.pop_front();
		}
		while (poses.size() > 2) {
			poses.pop_front();
		}
		aligner->step(only_manual ? now_s : wall);
		{
			std::lock_guard<std::mutex> lock(out_mutex);
			have_alignment = aligner->shown_valid;
			if (have_alignment) {
				alignment = to_xrt({ToQuat(aligner->shown_R), aligner->shown_t});
			}
		}
		marker_room_valid = have_alignment;
		update_marker();
		return true;
	}
	bool only_manual = false;
	std::atomic<bool> over{false}; //!< To start over on the next round.

	psvr2_lighthouse_sync(const psvr2_lighthouse_sync_params &params) : log_level(params.log_level)
	{
		diagnose = params.diagnose;
		record_max_bytes = params.record_max_bytes;
		if (params.record_dir != nullptr) {
			open_recording(params.record_dir);
		}

		const LogFn log = [this](const std::string &s) { LS_INFO(this, "Lighthouse sync: %s", s.c_str()); };
		const std::string dir = params.state_dir;

		SyncConfig cfg;
		cfg.dir = dir + "/"; // The solver would add a backslash.
		cfg.learn_timing = false;
		cfg.fresh_frame_only = true;
		sync = std::make_unique<Sync>(cfg, log);
		sync->SetStreamer("psvr2");
		// The solver expects the delay of a streamed headset. Here frames and head poses share a clock, and
		// what it would learn is only noise.
		sync->ForceExpo(0.0);

		const std::string name = params.openhouse_room_name != nullptr
		                             ? params.openhouse_room_name
		                             : lhos::default_room_name();
		room = std::make_unique<Room>(name, dir + "/openhouse_room", log);

		only_manual = params.manual;
		const char *method = std::getenv("PSVR2_LH_METHOD");
		if (method == nullptr || std::strcmp(method, "old") != 0) {
			aligner = std::make_unique<lhtiming::Aligner>(
			    name, dir, params.exposure_us,
			    [this](const std::string &s) { LS_INFO(this, "%s", s.c_str()); });
			aligner->engine.steady = params.steady_space;
		}

		if (!params.manual) {
			if(!marker.start(getenv("XDG_RUNTIME_DIR"))) LS_WARN(this,"LH headset marker disabled: runtime dir or producer lock unavailable");
			thread = std::thread([this] { run(); });
		}
	}

	~psvr2_lighthouse_sync()
	{
		{
			std::lock_guard<std::mutex> lock(in_mutex);
			stop = true;
		}
		in_cond.notify_all();
		if (thread.joinable()) {
			thread.join();
		}
		marker.clear();
		if(lane)lane->shutdown(); // solver may log; join before dependent state destruction
		if (recording != nullptr) {
			fclose(recording);
		}
	}

	void
	run()
	{
		std::unique_lock<std::mutex> lock(in_mutex);
		while (!stop) {
			const bool fast_poll=lane || (async_opt_in && shadow_recovery && freeze_after_lock);
			in_cond.wait_for(lock, std::chrono::milliseconds(fast_poll?10:50));
			if (stop) {
				break;
			}
			lock.unlock();
			process();
			lock.lock();
		}
	}

	void
	process()
	{
		if (process_timing()) {
			return;
		}
		if (over.exchange(false)) {
			invalidate_frame(now_s, "starting over, as asked");
		}
		maybe_solver_fault();
		if(lane && last_async_result>=0 && monotonic_s()-last_async_result>.35){late_good=-1;solver_locked=false;}
		const double work_start=shadow_recovery?monotonic_s():0;
		double consumed_s=0, phase_start=work_start;
		auto phase=[&](size_t i) {
			if (!shadow_recovery) return;
			const double end=monotonic_s();
			phase_max[i]=std::max(phase_max[i],1000*(end-phase_start)); phase_start=end;
		};
		if (shadow_recovery && last_process_end>0)
			idle_peak_ms=std::max(idle_peak_ms,1000*(work_start-last_process_end));
		std::vector<HeadPose> new_poses;
		std::deque<Frame4> new_frames;
		std::vector<DevicePosition> new_devices;
		{
			std::lock_guard<std::mutex> lock(in_mutex);
			worker_rp=rp;if(rp_trace)drain_rp();
			if(shadow_recovery) { consumed_s=monotonic_s(); head_queue_drops_snapshot=late_head_queue_drops; }
			new_poses.swap(in_poses);
			new_frames.swap(in_frames);
			new_devices.swap(in_devices);
			if (new_cameras) {
				new_cameras = false;
				std::copy(std::begin(in_cameras), std::end(in_cameras), std::begin(cameras));
				cameras_ready = true;
			}
		}

		phase(0);
		if (cameras_ready && !optics_sent) {
			optics_sent = true;
			std::string err;
			// Async starts only after successful calibration. Never call Sync
			// from ingress once ownership moved.
			if(!lane)cal_ok=sync->SetCalibration(cameras_to_json(cameras), &err);
			if (!cal_ok) {
				LS_WARN(this, "Lighthouse sync: camera calibration refused: %s", err.c_str());
			}
		}

		for (const HeadPose &p : new_poses) {
			if(lane && p.t_s<frame_since)continue;
			if(shadow_recovery) head_stage.observe(p.t_s,p.callback_s,p.arrived,consumed_s,p.lock_request_s,p.lock_acquired_s,monotonic_s());
			if (!poses.empty()) {
				if (p.t_s <= poses.back().t_s) {
					// Out-of-order without a known reset is not fresh frame evidence.
					if(enabled() && poses.back().t_s-p.t_s>.20){stop_recovery(monotonic_s(),health_gate.occluded?Phase::OCCLUDED:Phase::LOCKED);head_stamp=-1e20;}
					continue;
				} // stale transport sample
				follow_jump(poses.back(), p);
			}
			solver_call([p](Sync&s){s.OnHmdPose(p.t_s,p.q,p.p);});
			// Everything is on the headset's clock already.
			if (p.t_s - last_ping_s >= 1.0 || p.t_s < last_ping_s) {
				last_ping_s = p.t_s;
				solver_call([p](Sync&s){s.OnPing(p.t_s,p.t_s,p.t_s);});
			}
			poses.push_back(p);
			now_s = p.t_s;
			head_stamp=p.arrived;
		}
		while (poses.size() > 2 && (poses.front().t_s < now_s - 2.0 || (shadow_recovery && poses.size()>512))) {
			poses.pop_front();
		}

		phase(1);
		refresh_stations(); // establish the evidence generation before accepting delayed input
		for (const DevicePosition &d : new_devices) {
			if (!(chart_mode() && chart_body_blocked) && d.t_s >= frame_since) { solver_call([d](Sync&s){s.OnBodyPose((int)d.device,d.t_s,d.p);}); }
		}
		for (Frame4 &f : new_frames) {
			if(shadow_recovery) ld_stage.observe(f.t_s,f.callback_s,f.enqueued_s,consumed_s,f.lock_request_s,f.lock_acquired_s,monotonic_s());
			if(enabled() && started)++frames_seen;
			if (f.t_s < frame_since) { continue; }
			const double wall=monotonic_s();
			// R22 shadow: accept monotonic receipt freshness with a bounded pose
			// history window. A future frame still requires a real bracket later.
			const bool late_increasing=shadow_recovery && !started && f.t_s>late_ld_seen &&
				!poses.empty() && f.t_s>=poses.front().t_s && f.t_s<=now_s+.10 &&
				lhhealth::fresh(lhhealth::age(wall,f.arrived),.12);
			if(shadow_recovery && !started && f.t_s<=late_ld_seen)++late_duplicates;
			if(late_increasing){late_ld_seen=f.t_s;f.late_ld_new=true;}
			late_admit(f,wall,late_increasing);
			if(f.t_s>ld_vts_prev && f.t_s<=now_s+.10 && now_s-f.t_s<=.20){
				ld_stamp=f.arrived;ld_vts_prev=f.t_s;
				// A delayed classification must never import a photograph from an
				// unhealthy period just because the worker is healthy at release.
				f.bias_eligible=enabled() && started && collecting && geometry_ok && room->allow_publish &&
				    health_gate.armed && wall>=f.arrived && wall-f.arrived<=.12 &&
				    worker_rp.reasons(wall,head_stamp,ld_stamp,rp_profile_verified,live_recovery)==0;
				if(f.bias_eligible)++frames_eligible;
			}
			untracked.push_back(std::move(f));
			if(shadow_recovery && untracked.size()>MAX_QUEUED_FRAMES){++late_pending_drops;untracked.pop_front();}
		}
		track_spots();
		if(shadow_recovery && have_alignment && !started){
			if(!late_room_ok(monotonic_s())){trace_survey(monotonic_s(),"late room gate");late_reset();}
			else late_health(monotonic_s());
		}
		release_frames();

		phase(2);
		// Without head poses time stands still, and there is nothing to solve.
		if (lane || now_s >= next_tick_s || now_s < next_tick_s - 1.0) {
			next_tick_s = now_s + TICK_S;
			tick();
		}
		const double wall=monotonic_s();phase_start=wall;update_recovery(wall);last_worker=wall;
		update_marker();
		if (shadow_recovery) {
			const double end=monotonic_s();
			process_peak_ms=std::max(process_peak_ms,(end-work_start)*1000);
			phase(3);
			report_stage(end);
			last_process_end=monotonic_s();
		}
	}

	// Export only after frame invalidations and recovery have completed, using
	// a fresh accepted pose. No alignment/output state is mutated here.
	void update_marker(){
		if(!marker.active())return;
		const double wall=monotonic_s();
		xrt_pose show{};
		bool valid=false;
		{
			std::lock_guard<std::mutex> lock(out_mutex);
			valid=have_alignment;
			if(valid)show=displayed(wall);
		}
		if(!valid||!marker_room_valid||poses.empty()||head_stamp!=poses.back().arrived||
		   !(wall>=head_stamp && wall-head_stamp<=.20)){
			marker.clear();last_marker_wall=-1;return;
		}
		if(last_marker_wall>=0 && wall-last_marker_wall<.080)return;
		const auto&p=poses.back();
		const auto &ao=show.orientation;
		const auto &ap=show.position;
		const M3 R=ToM3(Quat{ao.w,ao.x,ao.y,ao.z});
		const V3 t={ap.x,ap.y,ap.z};
		const V3 head_lh=T(R)*(p.p-t);
		const V3 fwd_lh=T(R)*(ToM3(p.q)*V3(0.,0.,-1.));
		if(!std::isfinite(head_lh.x+head_lh.y+head_lh.z+fwd_lh.x+fwd_lh.y+fwd_lh.z)){
			marker.clear();last_marker_wall=-1;return;
		}
		struct timespec ts{};
		if(clock_gettime(CLOCK_REALTIME,&ts)){marker.clear();return;}
		const int64_t exp_ms=int64_t(ts.tv_sec)*1000+ts.tv_nsec/1000000;
		char line[192];
		const int n=snprintf(line,sizeof(line),"%lld %.4f %.4f %.4f %.4f %.4f %.4f\n",
		                    (long long)exp_ms,head_lh.x,head_lh.y,head_lh.z,fwd_lh.x,fwd_lh.y,fwd_lh.z);
		if(n<=0||size_t(n)>=sizeof(line)){marker.clear();return;}
		last_marker_wall=wall;
		marker.write_line(line,size_t(n)); // legacy seven fields unchanged
	}

	//! Writes a line of what was pushed, with in_mutex held.
	void
	record(const char *format, ...)
	{
		if (recording == nullptr) {
			return;
		}
		va_list args;
		va_start(args, format);
		const int written = vfprintf(recording, format, args);
		va_end(args);
		recorded_bytes += written > 0 ? (uint64_t)written : 0;
		const size_t length = strlen(format);
		if (record_max_bytes > 0 && recorded_bytes >= record_max_bytes && length > 0 && format[length - 1] == '\n') {
			fclose(recording);
			recording = nullptr;
		}
	}

	void
	record_hex(const uint8_t *data, size_t size)
	{
		for (size_t i = 0; recording != nullptr && i < size; i++) {
			fprintf(recording, "%02x", data[i]);
			recorded_bytes += 2;
		}
	}

private:
	void
	open_recording(const char *dir)
	{
		char name[64];
		const time_t now = time(nullptr);
		struct tm tm;
		lhos::local_time(now, tm);
		strftime(name, sizeof(name), "/recording-%Y%m%d-%H%M%S.txt", &tm);
		const std::string path = dir + std::string(name);
		recording = lhos::open_for_writing(path);
		if (recording == nullptr) {
			LS_WARN(this, "Lighthouse sync: can't record to %s: %s", path.c_str(), strerror(errno));
			return;
		}
		LS_INFO(this, "Lighthouse sync: recording to %s", path.c_str());
	}

	//! Serialized on the worker. No interpolation or delayed light may cross this boundary.
	void
	invalidate_frame(double at, const char *reason, bool reset_solver = true)
	{
		uint64_t old_gen, old_seq;
		bool was_valid;
		{
			std::lock_guard<std::mutex> lock(out_mutex);
			old_gen = accepted_gen;
			old_seq = accepted_seq;
			was_valid = have_alignment;
			started=false;collecting=false;proposal_until=-1;
			have_alignment = false;
		}
		marker.clear();last_marker_wall=-1;marker_room_valid=false;
		head_stamp=ld_stamp=ld_vts_prev=-1e20;geometry_ok=false;survey.clear();phase=Phase::LOCKED;
		late_latch_raw.clear();late_reset();late_blocked=false;late_good=late_cut=late_log=-1;
		survey_latch_snapshot={};survey_latch_valid=false;survey_channels.clear();survey_latch_channels.clear();survey_invalid.clear();survey_latch_invalid.clear();survey_channels_known=survey_latch_channels_known=false;survey_ingress=survey_votes=survey_candidate_resets=0;next_survey_diag=next_quality_diag=-1;last_survey_mask=~0u;
		late_last_wall=-1;late_ld_seen=late_ld_stamp=-1e20;late_gate={};
		late_reason="waiting for first latch";
		proposals=frames_seen=frames_eligible=tracks_submitted=tracks_vetoed=0;next_bias_log=0;last_reject="none";

		{ std::lock_guard<std::mutex> g(in_mutex);rp={};worker_rp={}; }health_gate={};
		frame_since = at;
		untracked.clear();
		held.clear();
		for (auto &v : tracks) { v.clear(); }
		poses.clear();
		sightings.clear();
		filter.stop();
		pending_fit = trusted = false;
		chart_pending=false;chart_cut=-1e18;
		good_since_s = at;
		if(lane){
			if(!async_terminal)lane->reset(at);
			++generation_seen;last_async_result=-1;
			const auto ours=solver_source_ours,settled=solver_source_settled;const auto epoch=solver_source_epoch;
			solver_call([=](Sync&s){s.SetRoomSource(ours,settled,epoch);});
			if(force_done.load(std::memory_order_acquire)<force_intent)queue_force();
			++solver_tag;async_requested_device=-1e20;next_stations_s=at;last_ping_s=-1e18;solver_locked=false;
		}else{
			if (reset_solver) { sync->InvalidateFrame(at); }
			generation_seen = sync->frame_generation();
		}
		LS_INFO(this, "LH output invalidated reason=%s valid=%d old_gen=%" PRIu64
		              " seq=%" PRIu64 " next_gen=%" PRIu64, reason, int(was_valid), old_gen, old_seq, generation_seen);
		(void)reason; (void)was_valid; (void)old_gen; (void)old_seq;
	}

	void
	follow_jump(const HeadPose &a, const HeadPose &b)
	{
		const double dt = b.t_s - a.t_s;
		const double step = norm(b.p - a.p);
		// The head can move during a tracking gap. Endpoints alone cannot tell
		// a room-origin change from the user turning: don't publish their difference.
		if (dt > JUMP_GAP_S || step > JUMP_M + JUMP_M_S * dt ||
		    RotDeg(ToM3(b.q) * T(ToM3(a.q))) > JUMP_DEG + JUMP_DEG_S * dt) {
			LS_INFO(this, "Lighthouse sync: headset frame uncertain, waiting for fresh observations");
			invalidate_frame(b.t_s, "head-pose-break");
		}
	}

	bool optics_sent = false, cal_ok = false, solver_locked = false;
	double last_ping_s = -1e18;

	//! Sets where the head was at a frame, false if that isn't known.
	bool
	head_at(Frame4 &f) const
	{
		for (size_t i = poses.size(); i-- > 1;) {
			const HeadPose &a = poses[i - 1];
			const HeadPose &b = poses[i];
			if (a.t_s > f.t_s) {
				continue;
			}
			const double dt = b.t_s - a.t_s;
			if (b.t_s < f.t_s || dt > MAX_POSE_GAP_S || dt <= 0) {
				return false;
			}
			const double at = (f.t_s - a.t_s) / dt;
			f.head_R = ToM3(Slerp(a.q, b.q, at));
			f.head_p = a.p + (b.p - a.p) * at;
			f.head_v = (b.p - a.p) * (1.0 / dt);
			const M3 turn = ToM3(b.q) * T(ToM3(a.q)); // Small, so its skew part is the angle.
			f.head_w =
			    V3{turn.m[2][1] - turn.m[1][2], turn.m[0][2] - turn.m[2][0], turn.m[1][0] - turn.m[0][1]} *
			    (0.5 / dt);
			return true;
		}
		return false;
	}

	//! Finds out which spots of the new frames were there before.
	void
	track_spots()
	{
		const double min_dot = std::cos(MATCH_DEG / kDeg);

		while (!untracked.empty()) {
			Frame4 &f = untracked.front();
			if (poses.empty() || poses.back().t_s < f.t_s) {
				if (untracked.size() > MAX_QUEUED_FRAMES || (shadow_recovery && monotonic_s()-f.arrived>.30)) {
					if(shadow_recovery)++late_no_bracket;
					untracked.pop_front();
					continue;
				}
				return;
			}

			if (!cameras_ready || !head_at(f)) {
				if(shadow_recovery && cameras_ready){
					if(!poses.empty() && f.t_s>=poses.front().t_s)++late_bad_gap;else ++late_no_bracket;
				}
				untracked.pop_front();
				continue;
			}
			if(f.late_ld_new && lhhealth::fresh(lhhealth::age(monotonic_s(),f.arrived),.30))
				late_ld_stamp=std::max(late_ld_stamp,f.arrived);
			if(f.late_epoch && (f.late_epoch!=late_epoch || f.t_s<=late_cut ||
			    !lhhealth::fresh(lhhealth::age(monotonic_s(),f.arrived),.30)))f.late_epoch=0;
			const M3 head = f.head_R;

			for (int c = 0; c < CAMERA_COUNT; c++) {
				auto &all = tracks[c];
				all.erase(std::remove_if(all.begin(), all.end(),
				                         [&](const auto &t) { return f.t_s - t->last_s > MAX_GAP_S; }),
				          all.end());

				const M3 room_cam = head * cameras[c].R;
				const size_t old_count = all.size();
				std::vector<Spot> kept;
				for (Spot &s : f.spots[c]) {
					V3 ray;
					if (!cameras[c].unproject(s.u, s.v, ray)) {
						continue;
					}
					cameras[c].project_equidistant(ray, s.u, s.v);
					const V3 dir = room_cam * ray;

					double best = min_dot;
					for (size_t i = 0; i < old_count; i++) {
						const double d = dot(dir, all[i]->dir);
						if (d > best) {
							best = d;
							s.track = all[i];
						}
					}
					if (s.track == nullptr) {
						s.track = std::make_shared<Track>(Track{dir, f.t_s, f.t_s, tracked_frames, tracked_frames, 0, 0, false, false});
						s.track->late_epoch=f.late_epoch;
						all.push_back(s.track);
					}
					kept.push_back(s);
				}
				// After all of the frame's spots were matched against where the tracks were.
				for (Spot &s : kept) {
					s.track->bias_clean &= f.bias_eligible;
					s.track->late_clean &= f.late_epoch!=0 && f.late_epoch==s.track->late_epoch;
					s.track->dir = room_cam * cameras[c].unproject_equidistant(s.u, s.v);
					s.track->last_s = f.t_s;
					s.track->area_px = std::max(s.track->area_px, s.area_px);
					// Two spots of a frame can be on one track.
					if (s.track->seen == 0 || s.track->last_frame != tracked_frames) {
						s.track->last_frame = tracked_frames;
						s.track->seen++;
					}
				}
				f.spots[c] = std::move(kept);
			}

			held.push_back(std::move(f));
			untracked.pop_front();
			tracked_frames++;
		}
	}

	//! Whether a spot is part of what a bigger one, that isn't a lamp, is the middle of.
	static bool
	beside_bigger(const Camera &cam, const std::vector<Spot> &spots, const Spot &s)
	{
		for (const Spot &o : spots) {
			// These are pixels of the equidistant lens, so they are angles too.
			if (o.area_px > s.area_px && !o.track->is_steady() && o.area_px <= MAX_AREA_PX &&
			    std::hypot((o.u - s.u) / cam.fx, (o.v - s.v) / cam.fy) < PANEL_DEG / kDeg) {
				return true;
			}
		}
		return false;
	}

	// Shadow-only counts of the actual release decisions. A count is one
	// spot in one camera frame, NOT an independent ray or burst.
	struct ReleaseStats {
		uint64_t frames=0, spots=0, steady=0, small=0, large=0, beside=0,
		         flash=0, nonflash=0, unstarted=0, add_false=0, first=0;
	};
	ReleaseStats release_stats[CAMERA_COUNT]{};
	double release_report_after=0;
	void report_release(){
		if(!shadow_recovery)return;
		const double wall=monotonic_s();
		if(wall<release_report_after)return;
		release_report_after=wall+5.;
		for(int c=0;c<CAMERA_COUNT;++c){
			auto&v=release_stats[c];
			LS_INFO(this,"LH release cam=%d frames=%" PRIu64 " spots=%" PRIu64 " steady=%" PRIu64
			        " small_nonflash=%" PRIu64 " too_large=%" PRIu64 " beside=%" PRIu64
			        " flash=%" PRIu64 " nonflash=%" PRIu64 " filter_unstarted=%" PRIu64
			        " filter_add_false=%" PRIu64 " filter_first=%" PRIu64 " held=%zu untracked=%zu",
			        c,v.frames,v.spots,v.steady,v.small,v.large,v.beside,v.flash,v.nonflash,
			        v.unstarted,v.add_false,v.first,held.size(),untracked.size());
			v={};
		}
	}

	//! Hands over the frames for which it is known how long their spots stayed, without the ones that did for long.
	void
	release_frames()
	{
		char buf[96];

		auto ready_to_release = [&](const Frame4 &f) {
			if (f.t_s < now_s - MAX_BURST_S - 2.0 * MAX_GAP_S) {
				return true;
			}
			for (int c = 0; c < CAMERA_COUNT; c++) {
				for (const Spot &s : f.spots[c]) {
					if (!s.track->is_steady() && (now_s - s.track->last_s) <= MAX_GAP_S) {
						return false;
					}
				}
			}
			return true;
		};
		while (!held.empty() && ready_to_release(held.front())) {
			const Frame4 &f = held.front();
			for (int c = 0; c < CAMERA_COUNT; c++) {
				auto& stats=release_stats[c];
				if(shadow_recovery)++stats.frames;
				int count = 0;
				std::string spots;
				for (const Spot &s : f.spots[c]) {
					if(shadow_recovery)++stats.spots;
					if (s.track->is_steady()) {
						if(shadow_recovery)++stats.steady;
						continue;
					}
					if (only_lasers && s.track->seen > LASER_FRAMES) {
						continue;
					}
					// 2.0 stations have no flash, their lasers come from one place.
					const bool flash = only_lasers || s.track->is_flash();
					if (!only_lasers) {
						if(!flash && s.track->area_px<SOLVER_AREA_PX){
							if(shadow_recovery)++stats.small;
							continue;
						}
						if(s.track->area_px>MAX_AREA_PX){
							if(shadow_recovery)++stats.large;
							continue;
						}
						if(beside_bigger(cameras[c],f.spots[c],s)){
							if(shadow_recovery)++stats.beside;
							continue;
						}
					}
					if(shadow_recovery) {
						if(flash)++stats.flash;else ++stats.nonflash;
					}
					const Camera &cam = cameras[c];
					const V3 ray = cam.unproject_equidistant(s.u, s.v);
					if (flash) {
						if(collecting && !only_lasers && !s.track->proof_seen && (!f.bias_eligible || !s.track->bias_clean)){
							++tracks_vetoed;s.track->proof_seen=true;
						}
						if (collecting && f.bias_eligible && s.track->bias_clean && !s.track->proof_seen && !only_lasers) {
							s.track->proof_seen=true;++tracks_submitted;
							auto prior=bias.veto_epoch;
							bias.ray(f.t_s,s.track->first_s,
							         f.head_p+f.head_R*cam.t,f.head_R*(cam.R*ray));
							if(bias.veto_epoch!=prior)last_reject=bias.reason;
							if(bias.veto_epoch!=prior && proposal_until>=0)
								stop_recovery(monotonic_s(),Phase::LOCKED);
						}
						if (late_track_ready(f, *s.track) &&
						    late_filter.add(late_station_places, f.t_s, c, f.head_R,
						                    f.head_p + f.head_R * cam.t,
						                    f.head_R * (cam.R * ray), s.track->seen,
						                    !s.track->late_counted)) {
							s.track->late_counted=true;
							if(survey_trace)++survey_votes;
						}
						if(shadow_recovery && !filter.started())++stats.unstarted;
						const bool first=!s.track->counted;
						if ((!chart_mode() || chart_cut <= -1e17 ||
						     s.track->first_s > chart_cut) &&
						    filter.add(station_places, f.t_s, c, f.head_R,
						               f.head_p + f.head_R * cam.t, f.head_R * (cam.R * ray),
						               s.track->seen, first)) {
							if(shadow_recovery && first)++stats.first;
							s.track->counted = true;
						} else if (shadow_recovery)
							++stats.add_false;
					}
					if (diagnose) {
						sightings.push_back({f.t_s, c, ray, f.head_R, f.head_p, f.head_w, f.head_v, -1,
						                     0});
					}
					// The solver takes half a pixel off. The detector reports no peak brightness.
					snprintf(buf, sizeof(buf), " %d %d %d 255",
					         (int)std::lround((s.u + 0.5) * 10.0),
					         (int)std::lround((s.v + 0.5) * 10.0), s.area_px);
					spots += buf;
					count++;
				}
				snprintf(buf, sizeof(buf), "F %d %u %lld 100 %d", c, frame_count, (long long)f.t_us,
				         count);
				const std::string line = buf + spots;
				if(lane && line.size()>32768){lane->abort();maybe_solver_fault();}
				else if(lane)solver_call([at=now_s,line](Sync&s){s.OnLine(at,line.c_str());});
				else sync->OnLine(now_s,line.c_str());
			}
			frame_count++;
			held.pop_front();
		}
		report_release();
	}

	void
	refresh_stations()
	{
		if(lane && async_terminal)return;
		if (now_s >= next_stations_s || now_s < next_stations_s - 1.0) {
			next_stations_s = now_s + STATIONS_S;
			Stations raw;
			std::map<std::string, int> channels;
			bool channels_known=true;
			std::map<std::string,bool> diag_invalid;
			{
				std::lock_guard<std::mutex> lock(in_mutex);
				raw = in_stations;
				channels = in_channels;
				for(const auto &c:invalid_channel){
					if(c.second)channels_known=false;
					if(survey_trace&&shadow_recovery&&diag_invalid.size()<OPENHOUSE_ROOM_MAX_BASES)
						diag_invalid.emplace(c);
				}
			}
			bool frame_break = false;
			RoomPort port{*this};
			std::function<bool(const Stations&,const Stations&,const lhchart::Move&)> rebase;
			const bool chart_channels=channels_known && channels.size()==3 &&
			   std::all_of(channels.begin(),channels.end(),[](const auto &p){return p.second==0;});
			if(chart_mode())
				rebase=[this,&channels](const Stations&a,const Stations&b,const lhchart::Move&m){
					for(const auto &p:b)if(!channels.count(p.first))return false;
					return chart_rebase(a,b,m);
				};
			const bool room_changed = room->update(port, raw, now_s, frame_break,!lane,rebase,chart_channels?&channels:nullptr);
			if(lane && (frame_break || async_room_epoch!=room->last.epoch ||
			   async_room_publish!=room->allow_publish || async_room_verified!=room->verified_snapshot ||
			   async_room_anchor.size()!=raw.size() || (!raw.empty() && !same_subset(async_room_anchor,raw)))){
				++solver_tag;async_room_anchor=raw;async_room_epoch=room->last.epoch;
				async_room_publish=room->allow_publish;async_room_verified=room->verified_snapshot;
				late_good=-1;solver_locked=false;
			}
			if(survey_trace&&shadow_recovery){
				survey_channels.clear();survey_invalid=std::move(diag_invalid);survey_channels_known=channels_known;unsigned count=0;
				for(const auto &p:channels){if(count++>=OPENHOUSE_ROOM_MAX_BASES)break;
					survey_channels[p.first]=p.second;}
			}
			room_stamp=monotonic_s();lh1_survey=channels_known && raw.size()==3 && std::all_of(raw.begin(),raw.end(),[&](const auto &entry){
				auto i=channels.find(entry.first);return i!=channels.end() && i->second==0;
			});
			geometry_ok=lh1_survey && matches_survey(raw) && !frame_break;
			// Geometry is an optical veto checked this same worker tick, not a health transition.
			if (frame_break) {
				if(have_alignment && shadow_recovery){
					late_blocked=true;
					if(survey_trace)trace_survey(room_stamp,room->hard_identity_break?"hard room identity break":"room/source/geometry break",
					                           !(last_survey_mask&lhsurvey::Sticky),&raw);
					late_reset();
				}
				bool locked = false;
				{
					std::lock_guard<std::mutex> lock(out_mutex);
					locked = freeze_after_lock && have_alignment;
				}

				if(shadow_recovery && room->hard_identity_break){
					stop_recovery(room_stamp,Phase::LOCKED);survey.clear();
					std::lock_guard<std::mutex> g(out_mutex);started=false;
				}
				if (locked && !(live_recovery && room->hard_identity_break)) {
					marker_room_valid=false;marker.clear();last_marker_wall=-1;
					LS_INFO(this, "LH output LOCKED: ignoring mid-session room/source/geometry break");
				} else {
					invalidate_frame(now_s, "room/source/geometry");
				}
			}
			if (room_changed && recording != nullptr) {
				std::lock_guard<std::mutex> lock(in_mutex);
				record("R ");
				record_hex((const uint8_t *)&room->last, sizeof(room->last));
				record("\n");
			}
			if(lane && (raw.size()>64 || std::any_of(raw.begin(),raw.end(),[](const auto&kv){return kv.first.size()>128;}))){
				lane->abort();maybe_solver_fault();return;
			}
			if(lane)solver_call([raw](Sync&s){s.SetStationsRaw(raw);});else sync->SetStationsRaw(raw);
			// Quality histories are indexed by station. Preserve every surviving
			// serial when sorted membership changes, never relabel old votes.
			std::vector<int> remap;
			const bool laser_mode = !raw.empty() && std::all_of(raw.begin(), raw.end(), [&](const auto &kv) {
				auto ch = channels.find(kv.first);
				return ch != channels.end() && ch->second > 0;
			});
			const bool mode_changed = laser_mode != only_lasers;
			only_lasers = laser_mode;
			bool changed_keys = raw.size() != used_stations.size();
			for (const auto &[serial, unused] : used_stations) {
				auto it = raw.find(serial);
				const int next = it == raw.end() ? -1 : (int)std::distance(raw.begin(), it);
				changed_keys |= next != (int)remap.size();
				remap.push_back(next);
			}
			if (mode_changed) {
				filter.set_lasers(only_lasers);
				filter.stop();
				trusted = pending_fit = false;
				good_since_s = now_s;
			}
			if (changed_keys) {
				filter.remap(remap);
				if (!is_good(filter.quality(now_s))) {
					trusted = pending_fit = false;
					good_since_s = now_s;
				}
			}
			if(!late_candidate.empty() && (!room->verified_snapshot || !lh1_survey || !same_subset(late_candidate,raw))){
				trace_survey(room_stamp,"candidate survey reset",false,&raw);late_reset();
			}
			used_stations = raw;
			station_places.clear();
			for (const auto &[serial, pose] : raw) {
				station_places.push_back(pose.first);
			}
			if(lane && (channels.size()>64 || std::any_of(channels.begin(),channels.end(),[](const auto&kv){return kv.first.size()>128;}))){
				lane->abort();maybe_solver_fault();return;
			}
			if(lane)solver_call([channels](Sync&s){s.SetChannels(channels);});else sync->SetChannels(channels);
		}

	}

	void
	tick()
	{
		if(lane){
			maybe_solver_fault();if(async_terminal)return;
			auto result=lane->take();
			if(result && result->native_break){invalidate_frame(now_s,"async-solver-generation");return;}
			if(result){
				++stage_ticks;tick_peak_ms=std::max(tick_peak_ms,result->tick_ms);
				const double completed_age=lhsolver::wall()-result->completed;
				const double request_age=lhsolver::wall()-result->requested;
				const bool valid=result->epoch==lane->token() && result->tag==solver_tag &&
				  completed_age>=0 && completed_age<=.15 && request_age>=0 && request_age<=.50 &&
				  result->device<=now_s && now_s-result->device<=.35 && !lane->fault();
				if(valid){
					++async_kept;last_async_result=monotonic_s();consume_tick(result->x,result->status);
				}else{++async_rejected;late_good=-1;solver_locked=false;}
				if(async_report<0 || monotonic_s()-async_report>=5.){
					const auto q=lane->stats();
					LS_INFO(this,"LH async depth=%zu highwater=%zu oldest_ms=%.1f request_ms=%.1f result_ms=%.1f tick_ms=%.1f kept=%" PRIu64
					        " rejected=%" PRIu64 " faults=%" PRIu64,q.depth,q.highwater,q.oldest_ms,1000*request_age,1000*completed_age,
					        result->tick_ms,async_kept,async_rejected,async_faults);
					async_report=monotonic_s();
				}
			}
			if(now_s>=async_requested_device+TICK_S && lane->request(now_s,solver_tag))async_requested_device=now_s;
			return;
		}
		const double tick_start=shadow_recovery?monotonic_s():0;
		const bool heavy=sync->WillStep(now_s);
		const Transform x = sync->Tick(now_s);
		if(shadow_recovery){++stage_ticks;tick_peak_ms=std::max(tick_peak_ms,1000*(monotonic_s()-tick_start));}
		if (sync->frame_generation() != generation_seen) { invalidate_frame(now_s, "solver-generation", false); return; }
		if(chart_pending){
			if(!heavy)return;
			if(!sync->VerifyRawRebase()){invalidate_frame(now_s,"native chart verification failed");return;}
			chart_pending=false;good_since_s=now_s;
		}
		const Sync::Status status = sync->GetStatus(now_s);
		consume_tick(x,status);
		if(have_alignment)maybe_async();
	}

	void consume_tick(const Transform &x,const Sync::Status &status){
		solver_locked=x.active && status.locked;
		if (now_s >= next_trust_s || now_s < next_trust_s - 1.0) {
			next_trust_s = now_s + TRUST_S;
			if (room->allow_publish && x.active && status.locked) {
				start_filter(x);
				update_trust();
			} else {
				trusted = pending_fit = false;
				good_since_s = now_s;
			}
		}
		if (diagnose && x.active && status.locked && now_s >= next_diagnosis_s && sightings.size() > 300) {
			next_diagnosis_s = now_s + 20.0;
			run_diagnosis(x);
		}
		if (room->allow_publish && trusted && x.active && status.locked) {
			publish();
		}

		if(shadow_recovery && have_alignment && !started) late_step(status,monotonic_s());

		if (now_s >= next_status_s || now_s < next_status_s - 20.0) {
			next_status_s = now_s + 10.0;
			const lighthouse_follow::Quality q = filter.quality(now_s);
			const M3 &R = filter.R();
			LS_DEBUG(this,
			         "Lighthouse sync: %s, solver: %d stations, %d sightings, %.2f deg; filter: %d stations, "
			         "%d bursts, %.0f%% near one, %.2f deg, %.0f%% of %d in rhythm; yaw %.2f deg, tilt %.2f deg, offset %.3f %.3f "
			         "%.3f m",
			         room->allow_publish && trusted && x.active && status.locked ? "aligned"
			         : have_alignment   ? "holding last verified fit"
			         : filter.started() ? "checking a fit"
			                            : "looking for the base stations",
			         status.nstations, status.n, status.med, q.stations, q.bursts, q.share * 100, q.median_deg,
			         q.rhythm * 100, q.times,
			         std::atan2(R.m[0][2] - R.m[2][0], R.m[0][0] + R.m[2][2]) * kDeg, TiltDeg(R), filter.t().x,
			         filter.t().y, filter.t().z);
			if (only_lasers && filter.started()) {
				std::string turns;
				for (int c = 0; c < CAMERA_COUNT; c++) {
					const V3 turn = filter.camera_turn(c) * kDeg;
					char buf[64];
					snprintf(buf, sizeof(buf), "; %.2f %.2f %.2f", turn.x, turn.y, turn.z);
					turns += buf;
				}
				LS_DEBUG(this,
				         "Lighthouse sync: known within %.2f deg and %.1f cm; cameras turned, deg%s",
				         filter.yaw_sd_deg(), filter.offset_sd_m() * 100, turns.c_str());
			}
		}
	}

	static bool same_subset(const Stations &reference,const Stations &raw){
		if(reference.empty())return false;
		for(const auto &[serial,pose]:reference){
			const auto it=raw.find(serial);if(it==raw.end())return false;
			if(!(norm(it->second.first-pose.first)<=.005 && RotDeg(it->second.second*T(pose.second))<=.25))return false;
		}
		return true;
	}

	// Worker-owned, observation only. Mask reports all reasons rather than
	// changing the existing ordered early-return policy.
	void trace_survey(double wall,const char *event,bool force=false,const Stations*observed=nullptr){
		if(!survey_trace || !shadow_recovery)return;
		const auto &cur=room->diagnostic_snapshot;
		const auto &old=survey_latch_snapshot;
		const auto &admitted=observed?*observed:used_stations;
		const bool identity=survey_latch_valid&&room->diagnostic_valid&&old.pid==cur.pid&&old.epoch==cur.epoch&&
		  !memcmp(old.room,cur.room,sizeof cur.room);
		const auto mask=lhsurvey::mask(late_blocked,accepted_gen==generation_seen,late_latch_raw,late_candidate,admitted,
		   room->verified_snapshot,room->allow_publish,lh1_survey,cal_ok,only_lasers,
		   lhhealth::fresh(lhhealth::age(wall,room_stamp),.65),identity,room->diagnostic_valid);
		// A fluctuating mask can never publish more than once per 5s except
		// explicit latch/confirmed break; steady snapshots once every 30s.
		if(!force && next_survey_diag>=0 && wall<next_survey_diag &&
		   !(mask!=last_survey_mask && wall>=next_survey_diag-25.))return;
		next_survey_diag=wall+30.;last_survey_mask=mask;
		LS_INFO(this,"LH survey %s mask=0x%04x sticky=%d gen=%" PRIu64 "/%" PRIu64 " seq=%" PRIu64
		        " latch=%zu candidate=%zu admitted=%zu raw_valid=%d verified=%d allow=%d lh1=%d cal=%d channel_known=%d/%d"
		        " late_ingress=%" PRIu64 " late_votes=%" PRIu64 " candidate_resets=%" PRIu64
		        " latch_pid=%d epoch=%" PRIu64 " seq=%u room=%.64s valid=%d"
		        " current_pid=%d epoch=%" PRIu64 " seq=%u room=%.64s settled=%d beat_age=%.3f",
		        event,mask,int(late_blocked),accepted_gen,generation_seen,accepted_seq,
		        late_latch_raw.size(),late_candidate.size(),admitted.size(),int(room->diagnostic_valid),
		        int(room->verified_snapshot),int(room->allow_publish),int(lh1_survey),int(cal_ok),int(survey_latch_channels_known),int(survey_channels_known),
		        survey_ingress,survey_votes,survey_candidate_resets,old.pid,old.epoch,old.seq,old.room,int(survey_latch_valid),cur.pid,cur.epoch,cur.seq,cur.room,
		        cur.settled,lhhealth::age(wall,cur.beat));
		auto raw_poses=[&](const char*which,const openhouse_room &r,bool valid,const std::map<std::string,int>&channels,const std::map<std::string,bool>&invalid){
			if(!valid)return;
			for(int i=0;i<std::min(r.count,OPENHOUSE_ROOM_MAX_BASES);++i){
				const auto &b=r.bases[i];
				const std::string serial(b.serial,strnlen(b.serial,sizeof b.serial));
				const auto ch=channels.find(serial);const auto bad=invalid.find(serial);
				LS_INFO(this,"LH survey %s serial=%.32s visible=%d placed=%d channel=%d channel_invalid=%d sigma=%.6f p=%.9f,%.9f,%.9f q_wxyz=%.9f,%.9f,%.9f,%.9f",
				        which,b.serial,b.visible,b.placed,ch==channels.end()?-1:ch->second,bad==invalid.end()?-1:int(bad->second),b.sigma,b.p[0],b.p[1],b.p[2],b.q[0],b.q[1],b.q[2],b.q[3]);
			}
		};
		// Full producer records distinguish unplaced/missing/raw change from
		// the admitted subset. Never print stale producer data as current.
		raw_poses("latch_raw",old,survey_latch_valid,survey_latch_channels,survey_latch_invalid);raw_poses("current_raw",cur,room->diagnostic_valid,survey_channels,survey_invalid);
		if(have_alignment&&filter.started()){
			const Quat q{alignment.orientation.w,alignment.orientation.x,alignment.orientation.y,alignment.orientation.z};
			const V3 t{alignment.position.x,alignment.position.y,alignment.position.z};
			const Quat c=ToQuat(filter.R());const V3 v=filter.t();
			const bool comparable=identity&&!late_blocked&&accepted_gen==generation_seen&&
			 !late_latch_raw.empty()&&same_subset(late_latch_raw,admitted)&&!poses.empty();
			const bool finite=std::isfinite(norm(t))&&std::isfinite(norm(v))&&
			 std::isfinite(c.w+c.x+c.y+c.z)&&std::isfinite(q.w+q.x+q.y+q.z);
			double delta=-1;
			if(comparable&&finite){
				const auto head=poses.back().p;const auto raw=T(ToM3(q))*(head-t);
				delta=norm(filter.R()*raw+v-head);
			}
			LS_INFO(this,"LH survey map comparable_guard=%d public_t=%.6f,%.6f,%.6f public_q=%.7f,%.7f,%.7f,%.7f legacy_candidate_t=%.6f,%.6f,%.6f legacy_candidate_q=%.7f,%.7f,%.7f,%.7f pivot_delta_m=%.6f",
			        int(comparable&&finite),t.x,t.y,t.z,q.w,q.x,q.y,q.z,v.x,v.y,v.z,c.w,c.x,c.y,c.z,delta);
		}

		auto deltas=[&](const char*which,const Stations&ref){
			unsigned count=0;
			for(const auto &[serial,p]:ref){
				if(count++>=OPENHOUSE_ROOM_MAX_BASES)break;
				const auto d=lhsurvey::difference(ref,admitted,serial);
				const auto q=ToQuat(p.second);
				LS_INFO(this,"LH survey %s serial=%.32s admitted=%d dp=%.6f dr=%.6f ref_p=%.9f,%.9f,%.9f ref_q=%.9f,%.9f,%.9f,%.9f",
				        which,serial.c_str(),int(d.present),d.metres,d.deg,p.first.x,p.first.y,p.first.z,q.w,q.x,q.y,q.z);
			}
		};
		deltas("latch_delta",late_latch_raw);deltas("candidate_delta",late_candidate);
		unsigned count=0;for(const auto &[serial,p]:admitted){
			if(count++>=OPENHOUSE_ROOM_MAX_BASES)break;
			const auto q=ToQuat(p.second);
			LS_INFO(this,"LH survey admitted serial=%.32s p=%.9f,%.9f,%.9f q_wxyz=%.9f,%.9f,%.9f,%.9f",
			        serial.c_str(),p.first.x,p.first.y,p.first.z,q.w,q.x,q.y,q.z);
		}
	}
	void trace_late_quality(const lighthouse_follow::Quality&q,const Sync::Status&status,double wall,double yaw,double offset,bool finite){
		if(!survey_trace||!shadow_recovery||wall<next_quality_diag)return;
		next_quality_diag=wall+30.;
		const bool fresh=late_filter.fresh_three(now_s,late_cut);
		const unsigned reason=(!trusted?1u:0u)|(status.nstations!=3?2u:0u)|(q.stations!=3?4u:0u)|
		 (!is_good(q)?8u:0u)|(!(q.median_deg>=0&&q.median_deg<=.11)?16u:0u)|
		 (!(yaw<=TRUST_YAW_SD_DEG&&offset<=TRUST_OFFSET_SD_M)?32u:0u)|
		 (q.bursts<12||q.share<.80||q.rhythm<.80?64u:0u)|(!fresh?128u:0u)|(!finite?256u:0u);
		LS_INFO(this,"LH survey late_filter veto=0x%x trusted=%d solver_locked=%d solver_stations=%d stations=%d bursts=%d med=%.5f share=%.3f times=%d rhythm=%.3f yaw_sd=%.5f offset_sd=%.5f fresh_three=%d",
		        reason,int(trusted),int(status.locked),status.nstations,q.stations,q.bursts,q.median_deg,q.share,q.times,q.rhythm,
		        yaw,offset,int(fresh));
	}

	void late_reset(){
		if(survey_trace&&shadow_recovery&&!late_candidate.empty())++survey_candidate_resets;
		late_filter.stop();late_candidate.clear();late_station_places.clear();late_good=-1;late_bad_since=-1;
		if(++late_epoch==0)++late_epoch;
	}
	// A brief age-only hole stops new evidence and resets the continuous good
	// dwell but does not erase already released clean observations. A hard
	// defect, >350 ms loss, or worker gap invalidates the whole candidate.
	bool late_health(double wall){
		if(!shadow_recovery || started || !have_alignment)return false;
		const unsigned m=worker_rp.reasons(wall,head_stamp,late_ld_stamp,rp_profile_verified,false);
		const unsigned age=lhhealth::HeadAge|lhhealth::LDAge;
		const bool armed=late_gate.tick(wall,m);
		const bool timeline=lhhealth::fresh(lhhealth::age(wall,last_worker),.30);
		const bool gap=late_last_wall>=0 && !(wall>=late_last_wall && wall-late_last_wall<=.35);
		late_last_wall=wall;
		if(!timeline || gap || (m&~age)){late_reset();return false;}
		if(m){
			late_good=-1;
			if(late_bad_since<0){
				late_bad_since=wall;
				// Invalidate unreleased tracks, but retain already-counted votes.
				if(++late_epoch==0)++late_epoch;
			}
			if(wall-late_bad_since>.35)late_reset();
			return false;
		}
		if(late_bad_since>=0){
			if(wall-late_bad_since>.35)late_reset();
			late_bad_since=-1;late_good=-1;
		}
		if(!armed){late_good=-1;return false;}
		return true;
	}
	bool late_room_ok(double wall) const{
		return !late_blocked && accepted_gen==generation_seen && !late_latch_raw.empty() &&
		 room->verified_snapshot && room->allow_publish && lh1_survey && used_stations.size()==3 &&
		 same_subset(late_latch_raw,used_stations) &&
		 (late_candidate.empty() || same_subset(late_candidate,used_stations)) &&
		 cal_ok && !only_lasers && lhhealth::fresh(lhhealth::age(wall,room_stamp),.65);
	}
	// Ingress only: a delayed release must never relabel an old observation.
	// Require a genuinely preceding head arrival, not a future sample from this batch.
	void late_admit(Frame4 &f,double wall,bool increasing){
		if(!shadow_recovery || started || late_candidate.empty() || !increasing ||
		   !late_room_ok(wall) || !late_gate.armed || late_bad_since>=0 ||
		   !lhhealth::fresh(lhhealth::age(wall,f.arrived),.12) ||
		   !lhhealth::fresh(lhhealth::age(f.arrived,last_worker),.30) ||
		   !(f.t_s>late_cut))return;
		double prior=-1;
		for(auto i=poses.rbegin();i!=poses.rend();++i)
			if(i->arrived<=f.arrived){prior=i->arrived;break;}
		if(worker_rp.reasons(f.arrived,prior,f.arrived,rp_profile_verified,false)==0){
			f.late_epoch=late_epoch;
			if(survey_trace)++survey_ingress;
		}
	}

	bool late_track_ready(const Frame4 &f,const Track &t) const{
		return !started && !late_candidate.empty() && f.late_epoch==late_epoch &&
		 t.late_clean && t.late_epoch==late_epoch && t.first_s>late_cut;
	}

	// A weaker initial public latch must not permanently prevent SHADOW proof.
	// Rebuild the follower's evidence on stable geometry; do not publish a pose.
	void late_step(const Sync::Status &status,double wall){
		if(!enabled() || live_recovery || !shadow_recovery || started || !have_alignment) return;
		auto reject=[&](const char *reason,bool reset){
			if(late_log<0 || wall-late_log>=5.){
				LS_INFO(this,"LH bias late wait: %s bracket_missing=%" PRIu64 " bracket_gap=%" PRIu64
				        " ld_duplicate_or_reordered=%" PRIu64 " pending_drop=%" PRIu64,
				        reason,late_no_bracket,late_bad_gap,late_duplicates,late_pending_drops);
				late_log=wall;
			}
			trace_survey(wall,reason);
			late_reason=reason;late_good=-1;if(reset)late_reset();
		};
		if(late_blocked || accepted_gen!=generation_seen || late_latch_raw.empty()){reject("latch frame unavailable",true);return;}
		if(!room->verified_snapshot || !room->allow_publish || !lh1_survey || used_stations.size()!=3 ||
		   !same_subset(late_latch_raw,used_stations)){reject("survey unavailable/changed",true);return;}
		if(poses.empty() || !late_health(wall)){reject("transport/health (brief age-only hold preserves clean proof)",false);return;}
		if(!status.locked || !solver_locked || !filter.started()){reject("solver not locked",true);return;}
		if(late_candidate.empty() || !same_subset(late_candidate,used_stations)){
			const M3 R=filter.R();const V3 t=filter.t();
			V3 middle{};for(const auto &p:used_stations)middle+=p.second.first*(1./3.);
			late_reset();late_filter.start(R,t,middle,now_s);
			late_candidate=used_stations;for(const auto &v:late_candidate)late_station_places.push_back(v.second.first);late_cut=now_s;reject("collecting fresh three-station evidence",false);return;
		}
		const auto quality=late_filter.quality(now_s);
		const M3 R=late_filter.R();const V3 t=late_filter.t();
		const double yaw=late_filter.yaw_sd_deg(),offset=late_filter.offset_sd_m();
		trace_late_quality(quality,status,wall,yaw,offset,std::isfinite(norm(t))&&std::isfinite(RotDeg(R)));
		if(!trusted || status.nstations!=3 || quality.stations!=3 ||
		   !is_good(quality) || !(quality.median_deg>=0 && quality.median_deg<=.11) ||
		   !(yaw<=TRUST_YAW_SD_DEG && offset<=TRUST_OFFSET_SD_M) ||
		   quality.bursts<12 || quality.share<.80 || quality.rhythm<.80 ||
		   !late_filter.fresh_three(now_s,late_cut) || !std::isfinite(norm(t)) ||
		   !std::isfinite(RotDeg(R))){
			reject("fresh strict optical quality",false);return;
		}
		if(late_good<0)late_good=wall;
		if(wall-late_good<std::max(4.,TRUST_NEXT_S))return;
		const Quat public_q={alignment.orientation.w,alignment.orientation.x,alignment.orientation.y,alignment.orientation.z};
		const V3 public_t={alignment.position.x,alignment.position.y,alignment.position.z};
		const M3 public_R=ToM3(public_q);
		const V3 raw_pivot=T(public_R)*(poses.back().p-public_t);
		std::vector<V3> stations;for(const auto &v:late_candidate)stations.push_back(v.second.first);
		bias.begin(now_s,{public_R,public_t},raw_pivot,stations);
		if(!bias.ready()){reject("bias initializer refused geometry",false);return;}
		{
			std::lock_guard<std::mutex> lock(out_mutex);
			survey=late_candidate;geometry_ok=true;output.set({public_q,public_t});started=true;
		}
		late_candidate.clear();late_reason="armed shadow";
		LS_INFO(this,"LH bias LATE_ARM SHADOW gen=%" PRIu64 " seq=%" PRIu64
		             " med=%.3f candidate_vs_public_deg=%.3f candidate_vs_public_pivot_m=%.4f",
		        accepted_gen,accepted_seq,quality.median_deg,RotDeg(R*T(public_R)),
		        norm(R*raw_pivot+t-poses.back().p));
	}

	void
	run_diagnosis(const Transform &x)
	{
		constexpr size_t COUNT = 2500;
		lighthouse_fit::Problem problem;
		const size_t step = sightings.size() / COUNT + 1;
		for (size_t i = 0; i < sightings.size(); i += step) {
			problem.sightings.push_back(sightings[i]);
		}
		std::string names;
		for (const auto &[serial, pose] : used_stations) {
			problem.stations.push_back(pose.first);
			names += " " + serial;
		}
		for (int c = 0; c < CAMERA_COUNT; c++) {
			problem.cameras[c] = {cameras[c].R, cameras[c].t};
		}
		problem.R = ToM3(x.q);
		problem.t = x.t;
		const auto say = [this](const std::string &s) { LS_DEBUG(this, "Lighthouse fit: %s", s.c_str()); };
		say("stations" + names);
		lighthouse_fit::diagnose(problem, say);
	}

	//! Lets the filter go on from what the solver found, unless it does well already.
	void
	start_filter(const Transform &x)
	{
		const M3 R = ToM3(x.q);
		if (filter.started()) {
			const lighthouse_follow::Quality q = filter.quality(now_s);
			// Compared at the head, where a turn about a far away origin is no big step.
			const V3 head = poses.empty() ? V3() : poses.back().p;
			const V3 raw = T(R) * (head - x.t);
			const double delta_m = norm(filter.R() * raw + filter.t() - head);
			const double delta_deg = RotDeg(filter.R() * T(R));
			const bool starved = now_s - candidate_since >= TRUST_FIRST_S && q.bursts < TRUST_BURSTS;
			const bool same = delta_m <= (starved ? TRUST_OFFSET_SD_M : TRUST_STEP_M) &&
			                  delta_deg <= (starved ? TRUST_YAW_SD_DEG : RESEED_DEG);
			if (is_good(q) || same) {
				pending_fit = false;
				return;
			}
			if (!pending_fit || RotDeg(pending_R * T(R)) > RESEED_DEG ||
			    norm(pending_R * raw + pending_t - head) > TRUST_STEP_M) {
				pending_fit = true;
				pending_R = R;
				pending_t = x.t;
				pending_since = now_s;
				return;
			}
			if (now_s - pending_since < RESEED_DWELL_S) { return; }
		}
		trusted = pending_fit = false;
		candidate_since = now_s;
		V3 middle;
		for (const V3 &p : station_places) {
			middle += p * (1.0 / (double)station_places.size());
		}
		filter.start(R, x.t, middle, now_s);
		good_since_s = now_s;
	}

	bool
	is_good(const lighthouse_follow::Quality &q) const
	{
		return q.stations >= 2 && q.bursts >= (only_lasers ? TRUST_LASER_BURSTS : TRUST_BURSTS) &&
		       q.share >= TRUST_SHARE && q.median_deg < TRUST_MEDIAN_DEG &&
		       (only_lasers || (q.times >= TRUST_TIMES && q.rhythm >= TRUST_RHYTHM));
	}

	//! Decides whether the filter's fit can be used.
	void
	update_trust()
	{
		if (!filter.started()) {
			return;
		}
		const bool chart_proof=chart_mode()&&chart_cut>-1e17;
		const lighthouse_follow::Quality q = filter.quality(now_s);
		if(chart_proof && (chart_pending || !is_good(q) || q.stations!=3 ||
		   !(q.median_deg>=0&&q.median_deg<=.11) || !filter.fresh_chart_verify(now_s,chart_cut))){
			trusted=false;good_since_s=now_s;return;
		}
		if (trusted) {
			// Without stations in view the last alignment is still the best there is.
			if (q.bursts >= TRUST_BURSTS && (q.share < LOST_SHARE || q.median_deg > LOST_MEDIAN_DEG)) {
				LS_INFO(this, "Lighthouse sync: lost the base stations, keeping the last alignment");
				trusted = false;
				filter.stop();
			}
			return;
		}

		if (!is_good(q) || filter.yaw_sd_deg() > TRUST_YAW_SD_DEG || filter.offset_sd_m() > TRUST_OFFSET_SD_M) {
			good_since_s = now_s;
			return;
		}
		if (now_s - good_since_s >= (chart_proof ? std::max(4.,TRUST_FIRST_S):(have_alignment ? TRUST_NEXT_S : TRUST_FIRST_S))) {
			trusted = true;
			LS_INFO(this, "Lighthouse sync: aligned, median error %.2f deg", q.median_deg);
		}
	}

	//! Moves the alignment towards the filter's, slowly unless it is far off.
	void
	publish()
	{
		M3 R = filter.R();
		V3 t = filter.t();

		// Single worker owns all writes. Never compute optical quality under the reader lock.
		if (!have_alignment && freeze_after_lock) {
			for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j)
				if (!std::isfinite(R.m[i][j])) return;
			if (!std::isfinite(t.x) || !std::isfinite(t.y) || !std::isfinite(t.z) ||
			    std::fabs(t.x) > 1.e30 || std::fabs(t.y) > 1.e30 || std::fabs(t.z) > 1.e30) return;
			const double a = filter.yaw_sd_deg(), m = filter.offset_sd_m();
			const auto q = filter.quality(now_s);
			if(chart_mode()&&chart_cut>-1e17 && (chart_pending || q.stations!=3 ||
			   !(q.median_deg>=0&&q.median_deg<=.11) || !filter.fresh_chart_verify(now_s,chart_cut)))return;
			if (!trusted || !filter.started() || !is_good(q) || !std::isfinite(a) ||
			    !std::isfinite(m) || a > TRUST_YAW_SD_DEG || m > TRUST_OFFSET_SD_M) {
				trusted = false;
				good_since_s = now_s;
				return;
			}
		}
		std::unique_lock<std::mutex> lock(out_mutex);
		if (have_alignment && freeze_after_lock) {
			return;
		}
		if (have_alignment) {
			const xrt_quat &o = alignment.orientation;
			const xrt_vec3 &p = alignment.position;
			const Quat old_q = {o.w, o.x, o.y, o.z};
			const V3 old_t = {p.x, p.y, p.z};
			// At the head again.
			const V3 head = poses.empty() ? V3() : poses.back().p;
			const V3 raw = T(R) * (head - t);
			const V3 old_head = ToM3(old_q) * raw + old_t;
			const double m = norm(old_head - head);
			const double deg = QuatDeg(old_q, ToQuat(R));
			const double part = std::max(m / (SLEW_M_S * TICK_S), deg / (SLEW_DEG_S * TICK_S));
			if (m < TRUST_STEP_M && part > 1.0) {
				R = ToM3(Slerp(old_q, ToQuat(R), 1.0 / part));
				t = old_head + (head - old_head) * (1.0 / part) - R * raw;
			}
		}
		const Quat q = ToQuat(R);
		const double q2 = q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z;
		if (!std::isfinite(q2) || std::fabs(q2 - 1.0) > 1.e-3) return;
		if(shadow_recovery && !have_alignment && room->verified_snapshot) late_latch_raw=used_stations;
		if(survey_trace && shadow_recovery && !have_alignment && room->diagnostic_valid){
			survey_latch_snapshot=room->diagnostic_snapshot;survey_latch_valid=true;survey_latch_channels=survey_channels;survey_latch_invalid=survey_invalid;survey_latch_channels_known=survey_channels_known;
		}
		if(enabled() && !have_alignment && filter.quality(now_s).stations==3 && room->verified_snapshot && used_stations.size()==3 &&
		   lh1_survey && !only_lasers && !poses.empty() && filter.quality(now_s).median_deg>=0 &&
		   filter.quality(now_s).median_deg<=.11){
			survey=used_stations;
			std::vector<V3> stations;for(const auto &v:survey)stations.push_back(v.second.first);
			bias.begin(now_s,{R,t},T(R)*(poses.back().p-t),stations);
			if(bias.ready()){output.set({q,t});started=true;}else survey.clear();
		}
		have_alignment = true;marker_room_valid=true;
		alignment.orientation = {(float)q.x, (float)q.y, (float)q.z, (float)q.w};
		alignment.position = {(float)t.x, (float)t.y, (float)t.z};
		accepted_gen = generation_seen;
		const auto seq = ++accepted_seq;
		lock.unlock();
		if (freeze_after_lock) {
			LS_INFO(this, "LH output LATCH gen=%" PRIu64 " seq=%" PRIu64
			              " q_wxyz=%.8f %.8f %.8f %.8f t=%.6f %.6f %.6f",
			        generation_seen, seq, q.w, q.x, q.y, q.z, t.x, t.y, t.z);
		}
		if(survey_trace && shadow_recovery && freeze_after_lock)trace_survey(monotonic_s(),"public latch",true);
		(void)seq;
	}
};


/*
 *
 * 'Exported' functions.
 *
 */

extern "C" struct psvr2_lighthouse_sync *
psvr2_lighthouse_sync_create(const struct psvr2_lighthouse_sync_params *params)
{
	try {
		return new psvr2_lighthouse_sync(*params);
	} catch (const std::exception &e) {
		U_LOG_IFL_E(params->log_level, "Lighthouse sync: %s", e.what());
		return nullptr;
	}
}

extern "C" void
psvr2_lighthouse_sync_reference(struct psvr2_lighthouse_sync **dst, struct psvr2_lighthouse_sync *src)
{
	struct psvr2_lighthouse_sync *old = *dst;
	if (old == src) {
		return;
	}
	if (src != nullptr) {
		src->refs++;
	}
	*dst = src;
	if (old != nullptr && --old->refs == 0) {
		delete old;
	}
}

extern "C" bool
psvr2_lighthouse_sync_set_calibration(struct psvr2_lighthouse_sync *ls, const uint8_t *data, size_t size)
{
	Camera cameras[CAMERA_COUNT];
	if (!read_cameras(data, size, cameras)) {
		return false;
	}

	std::lock_guard<std::mutex> lock(ls->in_mutex);
	if (!ls->have_cameras) {
		std::copy(std::begin(cameras), std::end(cameras), std::begin(ls->in_cameras));
		ls->have_cameras = true;
		ls->new_cameras = true;
		ls->in_block.assign(data, data + size);
		ls->record("C ");
		ls->record_hex(data, size);
		ls->record("\n");
	}
	return true;
}

extern "C" void
psvr2_lighthouse_sync_push_clock(struct psvr2_lighthouse_sync *ls, int64_t host_minus_vts_ns)
{
	std::lock_guard<std::mutex> lock(ls->in_mutex);
	if (!ls->have_clock || std::llabs(host_minus_vts_ns - ls->host_minus_vts_ns) > 1000000) {
		ls->record("K %" PRId64 "\n", host_minus_vts_ns);
	}
	ls->have_clock = true;
	ls->host_minus_vts_ns = host_minus_vts_ns;
}

extern "C" double
psvr2_lighthouse_sync_callback_stamp(const struct psvr2_lighthouse_sync *ls)
{
	return ls && ls->shadow_recovery ? monotonic_s() : 0;
}

extern "C" void
psvr2_lighthouse_sync_drop(struct psvr2_lighthouse_sync *ls, enum psvr2_lh_drop reason)
{
	if (ls && ls->shadow_recovery && (unsigned)reason < PSVR2_LH_N_DROP)
		ls->stage_drop[reason].fetch_add(1,std::memory_order_relaxed);
}

extern "C" void
psvr2_lighthouse_sync_push_head_pose(struct psvr2_lighthouse_sync *ls, const struct xrt_pose *pose, int64_t vts_ns)
{
	psvr2_lighthouse_sync_push_head_pose_at(ls,pose,vts_ns,0);
}

extern "C" void
psvr2_lighthouse_sync_push_head_pose_at(struct psvr2_lighthouse_sync *ls, const struct xrt_pose *pose, int64_t vts_ns, double callback_s)
{
	const xrt_quat &q = pose->orientation;
	const xrt_vec3 &p = pose->position;
	const double len = (double)q.w * q.w + (double)q.x * q.x + (double)q.y * q.y + (double)q.z * q.z;
	if (!(len > 0.5) || !std::isfinite(len + p.x + p.y + p.z)) {
		psvr2_lighthouse_sync_drop(ls,PSVR2_LH_SL_BAD_POSE);
		return;
	}

	const double request=ls->shadow_recovery?monotonic_s():0;
	std::lock_guard<std::mutex> lock(ls->in_mutex);
	const double acquired=ls->shadow_recovery?monotonic_s():0;
	ls->record("P %" PRId64 " %.7f %.7f %.7f %.7f %.5f %.5f %.5f\n", vts_ns, q.w, q.x, q.y, q.z, p.x, p.y, p.z);
	ls->in_poses.push_back({(double)vts_ns * 1e-9, Quat{q.w, q.x, q.y, q.z}, V3{p.x, p.y, p.z},monotonic_s(),callback_s,request,acquired});
	if(ls->shadow_recovery && ls->in_poses.size()>512){++ls->late_head_queue_drops;ls->in_poses.erase(ls->in_poses.begin());}
}

extern "C" void
psvr2_lighthouse_sync_push_ld(struct psvr2_lighthouse_sync *ls,
                              const uint8_t *data,
                              size_t size,
                              uint32_t last_imu_vts_us,
                              int64_t last_imu_vts_ns)
{
	psvr2_lighthouse_sync_push_ld_at(ls,data,size,last_imu_vts_us,last_imu_vts_ns,0);
}

extern "C" void
psvr2_lighthouse_sync_push_ld_at(struct psvr2_lighthouse_sync *ls,const uint8_t *data,
    size_t size,uint32_t last_imu_vts_us,int64_t last_imu_vts_ns,double callback_s)
{
	if (!ls) return;
	if (!data || size < LD_PAYLOAD_SIZE || data[0] != 'L' || data[1] != 'D') {
		psvr2_lighthouse_sync_drop(ls,size==0 ? PSVR2_LH_LD_EMPTY : (!data || size<LD_PAYLOAD_SIZE) ? PSVR2_LH_LD_BAD_SIZE : PSVR2_LH_LD_BAD_MAGIC);
		return;
	}

	// Overflow is expected and fine.
	const int32_t delta_us = (int32_t)(read_u32(data + LD_TIMESTAMP_OFFSET) - last_imu_vts_us);
	const int64_t vts_ns = last_imu_vts_ns + (int64_t)delta_us * 1000;

	Frame4 f;
	f.arrived=monotonic_s();
	f.t_us = vts_ns / 1000;
	f.t_s = (double)vts_ns * 1e-9;

	for (int c = 0; c < CAMERA_COUNT; c++) {
		const uint8_t *camera = data + LD_HEADER_SIZE + c * LD_CAMERA_SIZE;
		const size_t count = camera[0];
		f.spots[c].reserve(count);
		for (size_t i = 0; i < count; i++) {
			const uint8_t *led = camera + 3 + i * LD_LED_SIZE;
			const double left = read_u16(led + 5);
			const double right = read_u16(led + 7);
			const double top = read_u16(led + 9);
			const double bottom = read_u16(led + 11);
			const double m00 = read_u32(led + 13);
			if (right < left || bottom < top) {
				continue;
			}

			// The centre of intensity is finer than the bounding box.
			double x = (right - left) * 0.5;
			double y = (bottom - top) * 0.5;
			if (m00 > 0) {
				x = read_u32(led + 17) / m00;
				y = read_u32(led + 21) / m00;
			}

			// Coordinates are of the image at half the calibration's resolution.
			Spot s;
			s.u = (left + x) * 2.0 + 0.5;
			s.v = (top + y) * 2.0 + 0.5;
			// An ellipse in the bounding box.
			const double area = (right - left + 1.0) * (bottom - top + 1.0) * 4.0 * 0.785;
			s.area_px = (int)std::max(1.0, area);
			f.spots[c].push_back(std::move(s));
		}
	}

	{
		if (ls->shadow_recovery) f.lock_request_s=monotonic_s();
		std::lock_guard<std::mutex> lock(ls->in_mutex);
		if (ls->shadow_recovery) f.lock_acquired_s=monotonic_s();
		if (ls->recording != nullptr) {
			ls->record("L %" PRId64, f.t_us);
			for (int c = 0; c < CAMERA_COUNT; c++) {
				const uint8_t *camera = data + LD_HEADER_SIZE + c * LD_CAMERA_SIZE;
				ls->record(" %d:", camera[0]);
				ls->record_hex(camera + 3, camera[0] * LD_LED_SIZE);
			}
			ls->record("\n");
		}
		if(ls->shadow_recovery){f.callback_s=callback_s;f.enqueued_s=monotonic_s();}
		ls->in_frames.push_back(std::move(f));
		if (ls->in_frames.size() > MAX_QUEUED_FRAMES) {
			psvr2_lighthouse_sync_drop(ls,PSVR2_LH_LD_Q_FULL);
			ls->in_frames.pop_front();
		}
	}
}

extern "C" void
psvr2_lighthouse_sync_set_station(struct psvr2_lighthouse_sync *ls,
                                  const char *serial,
                                  const struct xrt_pose *pose,
                                  uint32_t channel)
{
	const xrt_quat &q = pose->orientation;
	const xrt_vec3 &p = pose->position;
	const double len = (double)q.w * q.w + (double)q.x * q.x + (double)q.y * q.y + (double)q.z * q.z;
	// The lighthouse driver hands out zero poses while it starts and stops.
	if (!(len > 0.9 && len < 1.1) || !std::isfinite(p.x + p.y + p.z)) {
		return;
	}

	std::lock_guard<std::mutex> lock(ls->in_mutex);
	const xrt_pose &last = ls->recorded_stations[serial];
	const int normalized = channel <= 16 ? (int)channel : 0;
	const auto old_channel = ls->recorded_channels.find(serial);
	if (ls->recording != nullptr && (memcmp(&last, pose, sizeof(*pose)) != 0 ||
	    old_channel == ls->recorded_channels.end() || old_channel->second != channel)) {
		ls->recorded_stations[serial] = *pose;
		ls->recorded_channels[serial] = channel;
		ls->record("S %s %u %.7f %.7f %.7f %.7f %.5f %.5f %.5f\n", serial, channel, q.w, q.x, q.y, q.z, p.x,
		           p.y, p.z);
	}
	ls->in_stations[serial] = {V3{p.x, p.y, p.z}, ToM3(Quat{q.w, q.x, q.y, q.z})};
	ls->in_channels[serial] = normalized;
	ls->invalid_channel[serial]=channel>16;
}

extern "C" void
psvr2_lighthouse_sync_set_station_letter(struct psvr2_lighthouse_sync *ls, const char *serial, char letter)
{
	const char order = letter == 'A' || letter == 'a' ? 'a' : letter == 'b' || letter == 'B' ? 'b'
	                                                      : letter == 'c' || letter == 'C'   ? 'c'
	                                                                                         : 0;
	if (order == 0) {
		return;
	}
	std::lock_guard<std::mutex> lock(ls->in_mutex);
	char &known = ls->in_letters[serial];
	if (known != order) {
		known = order;
		ls->record("M %s %c\n", serial, order);
	}
}

extern "C" void
psvr2_lighthouse_sync_start_over(struct psvr2_lighthouse_sync *ls)
{
	std::lock_guard<std::mutex> lock(ls->in_mutex);
	ls->over = true;
	ls->record("A\n");
}

extern "C" void
psvr2_lighthouse_sync_push_device(struct psvr2_lighthouse_sync *ls,
                                  uint32_t device,
                                  const struct xrt_vec3 *position,
                                  int64_t host_ns)
{
	if (!std::isfinite(position->x + position->y + position->z)) {
		return;
	}

	std::lock_guard<std::mutex> lock(ls->in_mutex);
	if (!ls->have_clock) {
		return;
	}
	const double t_s = (double)(host_ns - ls->host_minus_vts_ns) * 1e-9;
	// Lighthouse devices report hundreds of poses a second, the solver wants ten.
	auto last = ls->device_last_s.find(device);
	if (last != ls->device_last_s.end() && std::fabs(t_s - last->second) < 0.1) {
		return;
	}
	ls->device_last_s[device] = t_s;
	ls->record("D %u %" PRId64 " %.5f %.5f %.5f\n", device, host_ns, position->x, position->y, position->z);
	ls->in_devices.push_back({device, t_s, V3{position->x, position->y, position->z}});
}

extern "C" void
psvr2_lighthouse_sync_push_rp(struct psvr2_lighthouse_sync *ls,const uint8_t *b,size_t size,int64_t ns)
{
	// No packet: do not touch health or trace the previous packet's fields.
	if(!ls || size==0 || !ls->enabled())return;
	std::lock_guard<std::mutex> g(ls->in_mutex);
	ls->rp.push(b,size,ns>0?double(ns)*1e-9:-1.);
	ls->trace_rp(size,ns);
}

extern "C" bool
psvr2_lighthouse_sync_get_alignment(struct psvr2_lighthouse_sync *ls, struct xrt_pose *out_pose)
{
	std::lock_guard<std::mutex> lock(ls->out_mutex);
	if (ls->have_alignment) {
		*out_pose = ls->displayed(monotonic_s());
	}
	return ls->have_alignment;
}

extern "C" void
psvr2_lighthouse_sync_process(struct psvr2_lighthouse_sync *ls)
{
	// documented manual-only API: automatic worker is the sole ingress owner
	if(ls && !ls->thread.joinable())ls->process();
}
