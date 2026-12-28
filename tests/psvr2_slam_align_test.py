#!/usr/bin/env python3
# Copyright 2026, Monado contributors
# SPDX-License-Identifier: BSL-1.0
"""Move a simulated head while its tracking origin jumps, using the real SLAM code.

Runs the functions from psvr2.c with the real history, filter and dead reckoning
code, on simulated poses and IMU samples. Needs a C and C++ compiler and Eigen.
"""
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import subprocess
import tempfile

from psvr2_driver_compile_smoke import ROOT, render_config

source = (ROOT / "src/xrt/drivers/psvr2/psvr2.c").read_text()


def cut(start: str, end: str) -> str:
    a = source.index(start)
    return source[a:source.index(end, a)]


PREFIX = r"""
#undef NDEBUG
#include <assert.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include "math/m_api.h"
#include "math/m_filter_fifo.h"
#include "math/m_mathinclude.h"
#include "math/m_relation_history.h"
#include "math/m_vec3.h"
#include "tracking/t_dead_reckoning.h"
#include "util/u_logging.h"
#include "util/u_misc.h"
#include "util/u_time.h"
#include "psvr2_slam_align.h"
#define PSVR2_INFO(h, ...) (hidden++, (void)snprintf(line, sizeof(line), __VA_ARGS__))
#define PSVR2_DEBUG(h, ...) (logged++, (void)snprintf(debug_line, sizeof(debug_line), __VA_ARGS__))
#define PSVR2_WARN(h, ...) (warned++, (void)snprintf(line, sizeof(line), __VA_ARGS__))
struct psvr2_hmd {
	int data_lock; struct xrt_pose pose, last_slam_pose; struct psvr2_slam_align slam_align;
	timepoint_ns slam_jump_expected_until_ns, last_slam_received_ns, slam_switch_ns, last_slam_vts_ns;
	timepoint_ns last_imu_vts_ns, slam_aligned_vts_ns;
	uint32_t slam_log_poses_left; bool have_gravity_correction; struct xrt_vec3 gravity_correction;
	struct m_relation_history *slam_relation_history; struct m_ff_vec3_f32 *ff_gyro, *ff_accel;
};
static int hidden, logged, warned;
static char line[1024], debug_line[1024];
static timepoint_ns host_ns;
static void test_mutex_lock(int *m) { assert((*m)++ == 0); }
static void test_mutex_unlock(int *m) { assert(--(*m) == 0); }
static timepoint_ns test_now(void) { return host_ns; }
#define os_mutex_lock test_mutex_lock
#define os_mutex_unlock test_mutex_unlock
#define os_monotonic_get_ns test_now
void u_log(const char *f, int l, const char *n, enum u_logging_level v, const char *format, ...)
{ (void)f; (void)l; (void)n; (void)v; (void)format; }
enum u_logging_level u_log_get_global_level(void) { return U_LOGGING_WARN; }
"""

SUFFIX = r"""
#define MS ((timepoint_ns)U_TIME_1MS_IN_NS)
static struct psvr2_hmd hmd;
static timepoint_ns now;

/* How the head moves, and the headset's origin as seen from the one it started with. */
static double walk_m_s, sway_m, turn_rad_s;
static float origin_yaw;
static struct xrt_vec3 origin, accel_error;

static struct xrt_quat turn(float yaw) { return (struct xrt_quat){0, sinf(yaw / 2), 0, cosf(yaw / 2)}; }
static struct xrt_vec3 head_position(double t)
{ return (struct xrt_vec3){(float)(sway_m * sin(4 * t)), (float)(1.6 + 0.02 * sin(11 * t)), (float)(-walk_m_s * t)}; }
static struct xrt_quat head_orientation(double t)
{ return psvr2_slam_quat_mul(turn((float)(turn_rad_s * t)), (struct xrt_quat){sinf(0.2f), 0, 0, cosf(0.2f)}); }
static float noise(float size) { return size * ((float)rand() / (float)RAND_MAX * 2 - 1); }

static void imu(double t)
{
	struct xrt_quat q = head_orientation(t), inverse;
	math_quat_invert(&q, &inverse);
	struct xrt_vec3 gyro = {0, (float)turn_rad_s, 0};
	struct xrt_vec3 accel = {(float)(-16 * sway_m * sin(4 * t)), (float)(MATH_GRAVITY_M_S2 - 121 * 0.02 * sin(11 * t)), 0};
	math_quat_rotate_vec3(&inverse, &gyro, &gyro);
	math_quat_rotate_vec3(&inverse, &accel, &accel);
	accel = m_vec3_add(accel, m_vec3_add(accel_error, (struct xrt_vec3){noise(0.05f), noise(0.05f), noise(0.05f)}));
	m_ff_vec3_f32_push(hmd.ff_gyro, &gyro, (uint64_t)now);
	m_ff_vec3_f32_push(hmd.ff_accel, &accel, (uint64_t)now);
	hmd.last_imu_vts_ns = now;
}

static void slam(double t, float broken)
{
	struct xrt_vec3 p = m_vec3_add(head_position(t), (struct xrt_vec3){noise(1e-4f), noise(1e-4f), noise(1e-4f)});
	hmd.pose.orientation = psvr2_slam_quat_mul(turn(-origin_yaw), head_orientation(t));
	hmd.pose.position = psvr2_slam_yaw_rotate(-origin_yaw, m_vec3_sub(p, origin));
	hmd.pose.position.x += broken;
	hmd.last_slam_pose = hmd.pose;
	hmd.last_slam_vts_ns = now;
	os_mutex_lock(&hmd.data_lock);
	align_slam_pose(&hmd, now);
	os_mutex_unlock(&hmd.data_lock);
	struct xrt_space_relation rel = {.pose = hmd.pose, .relation_flags = XRT_SPACE_RELATION_BITMASK_ALL};
	rel.relation_flags = (enum xrt_space_relation_flags)(XRT_SPACE_RELATION_ORIENTATION_VALID_BIT |
		XRT_SPACE_RELATION_POSITION_VALID_BIT | XRT_SPACE_RELATION_ORIENTATION_TRACKED_BIT |
		XRT_SPACE_RELATION_POSITION_TRACKED_BIT);
	m_relation_history_push_with_motion_estimation(hmd.slam_relation_history, &rel, now);
}

/* Runs the headset for a while: IMU at 2 kHz, and poses at 62.5 Hz unless there is a gap. */
static void run(timepoint_ns duration, bool poses)
{
	for (timepoint_ns end = now + duration; now < end;) {
		now += MS / 2;
		host_ns = now;
		imu(time_ns_to_s(now));
		if (poses && now % (16 * MS) == 0) {
			slam(time_ns_to_s(now), 0);
		}
	}
}

static float position_error(void)
{ return m_vec3_len(m_vec3_sub(hmd.pose.position, head_position(time_ns_to_s(hmd.last_slam_vts_ns)))); }
static float yaw_error(void)
{
	struct xrt_quat q = hmd.pose.orientation, h = head_orientation(time_ns_to_s(hmd.last_slam_vts_ns));
	return 2 * acosf(fminf(1, fabsf(q.x * h.x + q.y * h.y + q.z * h.z + q.w * h.w)));
}
static void start(double walk, double sway, double turning, struct xrt_vec3 error)
{
	if (hmd.slam_relation_history != NULL) {
		m_relation_history_destroy(&hmd.slam_relation_history);
		m_ff_vec3_f32_free(&hmd.ff_gyro);
		m_ff_vec3_f32_free(&hmd.ff_accel);
	}
	U_ZERO(&hmd);
	m_relation_history_create(&hmd.slam_relation_history);
	m_ff_vec3_f32_alloc(&hmd.ff_gyro, 8192);
	m_ff_vec3_f32_alloc(&hmd.ff_accel, 8192);
	now = 1000 * MS;
	hidden = logged = warned = 0;
	walk_m_s = walk; sway_m = sway; turn_rad_s = turning; accel_error = error;
	origin_yaw = 0; origin = (struct xrt_vec3){0};
	run(2500 * MS, true);
	assert(hidden == 0 && logged == 0);
}
/* As measured on a headset: poses go on for a moment, stop, and start again at zero where the head is. */
static void flip_see_through(timepoint_ns before_gap, timepoint_ns gap)
{
	host_ns = now;
	psvr2_expect_slam_jump(&hmd, true);
	psvr2_expect_slam_jump(&hmd, false);
	run(before_gap, true);
	run(gap, false);
	origin = head_position(time_ns_to_s(now));
	origin_yaw += 0.02f;
	run(500 * MS, true);
}

int main(void)
{
	const struct xrt_vec3 none = {0}, bias = {0.06f, -0.08f, 0.05f};
	const struct { const char *name; double walk, sway, turning; float limit; } cases[] = {
		{"still", 0, 0, 0, 0.04f},
		{"walking", 1.0, 0, 0, 0.05f},
		{"swaying", 0.3, 0.1, 0, 0.06f},
		{"walking and turning", 1.0, 0.05, 1.0, 0.12f},
	};
	for (size_t i = 0; i < ARRAY_SIZE(cases); i++) {
		start(cases[i].walk, cases[i].sway, cases[i].turning, bias);
		flip_see_through(0, 800 * MS);
		assert(hidden == 1);
		const float on = position_error();
		run(3000 * MS, true);
		flip_see_through(300 * MS, 1100 * MS);
		printf("%s: %.3f m off after on, %.3f m after off\n", cases[i].name, on, position_error());
		assert(hidden == 2 && warned == 0);
		assert(on < cases[i].limit && position_error() < 2 * cases[i].limit && yaw_error() < 0.02f);
	}
	/* Before the switch, the poses after it and those after the hidden jump, and the IMU check. */
	printf("%s\n%s\n", line, debug_line);

	/* Switching back at once has no new gravity estimate, and uses the old one. */
	start(1.0, 0, 0, bias);
	flip_see_through(0, 800 * MS);
	assert(logged == 1 + 1 + 20);
	flip_see_through(0, 800 * MS);
	assert(hidden == 2 && position_error() < 0.12f);

	/* Without a believable gravity it holds the position, as if the head stood still. */
	start(1.0, 0, 0, (struct xrt_vec3){0, 0, 9.0f});
	flip_see_through(0, 800 * MS);
	assert(hidden == 1 && warned >= 1 && fabsf(position_error() - 0.8f) < 0.05f);

	/* Brisk but real movement is never touched. */
	start(2.0, 0, 6.0, none);
	hmd.slam_jump_expected_until_ns = INT64_MAX;
	run(3000 * MS, true);
	assert(hidden == 0 && position_error() < 1e-3f && yaw_error() < 5e-3f);

	/* The first pose after a switch counts even if it takes longer than the window. */
	start(0, 0, 0.3, none);
	flip_see_through(0, 3500 * MS);
	assert(hidden == 1 && position_error() < 0.5f && yaw_error() < 0.02f);

	/* Out of the window, jumps are the headset's own corrections and stay visible. */
	run(4000 * MS, true);
	const float before = position_error();
	origin.x += 1.0f;
	run(100 * MS, true);
	assert(hidden == 1 && position_error() > before + 0.4f);

	/* A broken pose must not poison the alignment. */
	psvr2_expect_slam_jump(&hmd, true);
	struct psvr2_slam_align saved = hmd.slam_align;
	now += 16 * MS;
	slam(time_ns_to_s(now), NAN);
	assert(hidden == 1 && saved.yaw == hmd.slam_align.yaw && saved.offset.x == hmd.slam_align.offset.x);
	return 0;
}
"""

with tempfile.TemporaryDirectory() as directory:
    temp = Path(directory)
    (temp / "xrt").mkdir()
    for name in ("xrt_config_build.h", "xrt_config_have.h"):
        template = ROOT / "src/xrt/include/xrt" / (name + ".cmake_in")
        (temp / "xrt" / name).write_text(render_config(template.read_text()))
    code = (PREFIX + cut("/* How long after a see-through switch", "\nDEBUG_GET_ONCE")
            + cut("/*!\n * Whether the headset may be moving", "\nstatic xrt_result_t\npsvr2_hmd_get_tracked_pose(")
            + cut("static void\nlog_slam_pose(", "\nstatic void\nprocess_slam_record(") + SUFFIX)
    (temp / "test.c").write_text(code)
    aux = ROOT / "src/xrt/auxiliary"
    flags = ["-O2", "-D_GNU_SOURCE", "-I", str(temp), "-isystem", "/usr/include/eigen3"]
    for include in (ROOT / "src/xrt/include", aux, ROOT / "src/xrt/drivers/psvr2"):
        flags += ["-I", str(include)]
    sources = [temp / "test.c", aux / "math/m_base.cpp", aux / "math/m_filter_fifo.c", aux / "math/m_predict.c",
               aux / "math/m_quatexpmap.cpp", aux / "math/m_relation_history.cpp",
               aux / "tracking/t_dead_reckoning.c"]

    def build(path: Path) -> str:
        out = temp / (path.name + ".o")
        compiler = ["c++", "-std=c++17"] if path.suffix == ".cpp" else ["cc", "-std=gnu11"]
        strict = ["-Wall", "-Wextra", "-Werror", "-Wno-unused-parameter"] if path.parent == temp else []
        subprocess.run(compiler + flags + strict + ["-c", str(path), "-o", str(out)], check=True)
        return str(out)

    with ThreadPoolExecutor() as pool:
        objects = list(pool.map(build, sources))
    subprocess.run(["c++", *objects, "-pthread", "-lm", "-o", str(temp / "test")], check=True)
    subprocess.run([str(temp / "test")], check=True, timeout=60)
print("PS VR2 tracking jump hiding: OK")
