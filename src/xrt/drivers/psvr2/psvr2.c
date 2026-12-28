// Copyright 2020-2021, Collabora, Ltd.
// Copyright 2023, Jan Schmidt
// Copyright 2024, Joel Valenciano
// Copyright 2025, Beyley Cardellio
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  PSVR2 HMD device
 *
 * @author Jan Schmidt <jan@centricular.com>
 * @author Jakob Bornecrantz <jakob@collabora.com>
 * @author Rylie Pavlik <rylie.pavlik@collabora.com>
 * @author Joel Valenciano <joelv1907@gmail.com>
 * @author Beyley Cardellio <ep1cm1n10n123@gmail.com>
 * @ingroup drv_psvr2
 */

#include "xrt/xrt_device.h"
#include "xrt/xrt_prober.h"
#include "xrt/xrt_tracking.h"

#include "os/os_threading.h"
#include "os/os_time.h"

#include "math/m_api.h"
#include "math/m_clock_tracking.h"
#include "math/m_mathinclude.h"
#include "math/m_relation_history.h"
#include "math/m_vec3.h"
#include "math/m_space.h"

#include "tracking/t_dead_reckoning.h"

#include "util/u_misc.h"
#include "util/u_debug.h"
#include "util/u_file.h"
#include "util/u_device.h"
#include "util/u_distortion_mesh.h"
#include "util/u_frame.h"
#include "util/u_logging.h"
#include "util/u_sink.h"
#include "util/u_time.h"
#include "util/u_trace_marker.h"
#include "util/u_var.h"
#include "util/u_debug.h"

#include <stdio.h>
#include <assert.h>
#include <fcntl.h>
#include <errno.h>
#include <inttypes.h>
#include <limits.h>
#include <libusb.h>
#include <stdlib.h>
#include <sys/mman.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <sys/time.h>
#include <unistd.h>

#include "psvr2.h"
#include "psvr2_gaze_calibration.h"
#include "psvr2_interface.h"
#include "psvr2_lighthouse_sync.h"


/*
 *
 * Structs and defines.
 *
 */

// @todo Once clang format is updated in CI, remove this
// clang-format off
#define SLAM_POSE_CORRECTION {.orientation = {.x = 0, .y = 0, .z = sqrt(2) / 2, .w = sqrt(2) / 2}}
// clang-format on

/* How long after a see-through switch the headset may still move its tracking origin. */
#define SLAM_JUMP_WINDOW_NS (3 * (timepoint_ns)U_TIME_1S_IN_NS)
/* How many poses to log after a see-through switch, and again after a gap or jump. */
#define SLAM_LOG_POSES 20
/* How much movement the gravity estimate looks at, and over how long it measures the speed at either end. */
#define GRAVITY_WINDOW_NS (500 * (timepoint_ns)U_TIME_1MS_IN_NS)
#define GRAVITY_SPEED_NS (50 * (timepoint_ns)U_TIME_1MS_IN_NS)
#define GRAVITY_STEPS 50
/* The length of gap to check the accelerometer against known poses with. */
#define CARRY_CHECK_NS (1100 * (timepoint_ns)U_TIME_1MS_IN_NS)

DEBUG_GET_ONCE_FLOAT_OPTION(psvr2_default_brightness, "PSVR2_DEFAULT_BRIGHTNESS", 1.0f)

DEBUG_GET_ONCE_LOG_OPTION(psvr2_log, "PSVR2_LOG", U_LOGGING_WARN)

DEBUG_GET_ONCE_NUM_OPTION(psvr2_camera_mode, "PSVR2_CAMERA_MODE", PSVR2_CAMERA_MODE_BOTTOM_SBS_BC4)

DEBUG_GET_ONCE_OPTION(psvr2_camera_capture_dir, "PSVR2_CAMERA_CAPTURE_DIR", NULL)

DEBUG_GET_ONCE_OPTION(psvr2_camera_share_path, "PSVR2_CAMERA_SHARE_PATH", NULL)
DEBUG_GET_ONCE_OPTION(psvr2_gaze_share_path, "PSVR2_GAZE_SHARE_PATH", NULL)
DEBUG_GET_ONCE_OPTION(psvr2_vi_capture_path, "PSVR2_VI_CAPTURE_PATH", NULL)
DEBUG_GET_ONCE_OPTION(psvr2_vd_capture_dir, "PSVR2_VD_CAPTURE_DIR", NULL)
DEBUG_GET_ONCE_BOOL_OPTION(psvr2_vi_large_transfers, "PSVR2_VI_LARGE_TRANSFERS", false)
DEBUG_GET_ONCE_BOOL_OPTION(psvr2_vd_large_transfers, "PSVR2_VD_LARGE_TRANSFERS", false)
DEBUG_GET_ONCE_BOOL_OPTION(psvr2_lighthouse_sync, "PSVR2_LIGHTHOUSE_SYNC", false)
DEBUG_GET_ONCE_OPTION(psvr2_lighthouse_sync_record, "PSVR2_LIGHTHOUSE_SYNC_RECORD", NULL)
DEBUG_GET_ONCE_NUM_OPTION(psvr2_lighthouse_sync_exposure_us, "PSVR2_LIGHTHOUSE_SYNC_EXPOSURE_US", 0)
DEBUG_GET_ONCE_BOOL_OPTION(psvr2_experimental_hmd_haptics, "PSVR2_EXPERIMENTAL_HMD_HAPTICS", false)

static void
psvr2_usb_stop(struct psvr2_hmd *hmd);

static void
psvr2_usb_destroy(struct psvr2_hmd *hmd);

static const char *
psvr2_get_camera_share_path(void)
{
	const char *configured_path = debug_get_option_psvr2_camera_share_path();
	if (configured_path != NULL) {
		return configured_path;
	}

	static char default_path[PATH_MAX];
	const char *runtime_dir = getenv("XDG_RUNTIME_DIR");
	int length = runtime_dir != NULL
	                 ? snprintf(default_path, sizeof(default_path), "%s/psvr2-camera.bin", runtime_dir)
	                 : snprintf(default_path, sizeof(default_path), "/run/user/%u/psvr2-camera.bin", getuid());
	if (length < 0 || (size_t)length >= sizeof(default_path)) {
		return NULL;
	}
	return default_path;
}

static void
psvr2_hmd_destroy(struct xrt_device *xdev)
{
	struct psvr2_hmd *hmd = psvr2_hmd(xdev);

	/* Stop the motor worker while the USB device is still available. */
	if (hmd->haptic_thread.initialized) {
		os_thread_helper_destroy(&hmd->haptic_thread);
	}
	/* The status callback can still run after this, so the lock is kept. */
	psvr2_see_through_stop(hmd);
	/* The keepalive uses the device; stop it before stopping USB. Keep the
	 * eye data itself alive until every USB callback has finished. */
	if (hmd->et_data.eye_tracking_thread.initialized) {
		os_thread_helper_stop_and_wait(&hmd->et_data.eye_tracking_thread);
	}
	if (hmd->usb_thread.initialized) {
		os_thread_helper_lock(&hmd->usb_thread);
		hmd->usb_complete = 1;
		os_thread_helper_unlock(&hmd->usb_thread);
		os_thread_helper_destroy(&hmd->usb_thread);
	}
	psvr2_usb_destroy(hmd);
	/* Fed by the USB thread. The lighthouse driver may still hold a reference. */
	psvr2_lighthouse_sync_reference(&hmd->lighthouse_sync, NULL);
	psvr2_free_et_data(hmd);

	if (hmd->camera_shared_map != NULL) {
		munmap(hmd->camera_shared_map, hmd->camera_shared_map_size);
	}
	if (hmd->camera_shared_fd >= 0) {
		close(hmd->camera_shared_fd);
	}
	if (hmd->gaze_image_shared_map != NULL) {
		munmap(hmd->gaze_image_shared_map, hmd->gaze_image_shared_map_size);
	}
	if (hmd->gaze_image_shared_fd >= 0) {
		close(hmd->gaze_image_shared_fd);
	}

	// @note We appear to be hitting a bug in libusb, so this is commented out
	//       see: https://github.com/libusb/libusb/issues/1605
	// if (hmd->dev != NULL) {
	// 	libusb_close(hmd->dev);
	// }

	if (hmd->ctx != NULL) {
		libusb_exit(hmd->ctx);
	}

	// Remove the variable tracking.
	u_var_remove_root(hmd);
	psvr2_see_through_destroy(hmd);

	m_ff_vec3_f32_free(&hmd->ff_gyro);
	m_ff_vec3_f32_free(&hmd->ff_accel);
	if (hmd->slam_relation_history != NULL) {
		m_relation_history_destroy(&hmd->slam_relation_history);
	}
	if (hmd->data_lock_initialized) {
		os_mutex_destroy(&hmd->data_lock);
	}
	u_device_free(&hmd->base);
}

static xrt_result_t
psvr2_compute_distortion(struct xrt_device *xdev, uint32_t view, float u, float v, struct xrt_uv_triplet *result)
{
	struct psvr2_hmd *hmd = psvr2_hmd(xdev);

	psvr2_compute_distortion_asymmetric(hmd->distortion_calibration, result, view, u, v);

	return XRT_SUCCESS;
}

static xrt_result_t
psvr2_hmd_update_inputs(struct xrt_device *xdev)
{
	struct psvr2_hmd *hmd = psvr2_hmd(xdev);

	timepoint_ns now = os_monotonic_get_ns();

	os_mutex_lock(&hmd->data_lock);
	/* Applications must not also react to the button while it toggles see-through. */
	hmd->base.inputs[1].value.boolean = hmd->function_button && !psvr2_see_through_enabled(hmd);
	hmd->base.inputs[1].timestamp = now;
	os_mutex_unlock(&hmd->data_lock);

	return XRT_SUCCESS;
}

/*!
 * Whether the headset may be moving its tracking origin.
 *
 * Goes by the last pose, so this stays true during a gap in the poses and for
 * the first one after it, however long the gap is.
 */
static bool
slam_jump_expected(struct psvr2_hmd *hmd)
{
	return hmd->last_slam_received_ns < hmd->slam_jump_expected_until_ns;
}

static void
hmd_get_raw_tracker_pose(struct psvr2_hmd *hmd, timepoint_ns at_timestamp_ns, struct xrt_space_relation *out_relation)
{
	struct xrt_space_relation latest_relation;
	timepoint_ns latest_relation_ts;
	if (!m_relation_history_get_latest(hmd->slam_relation_history, &latest_relation_ts, &latest_relation)) {
		*out_relation = (struct xrt_space_relation)XRT_SPACE_RELATION_ZERO;
		return;
	}

	if (at_timestamp_ns <= latest_relation_ts) {
		m_relation_history_get(hmd->slam_relation_history, at_timestamp_ns, out_relation);
		return;
	}

	// The headset stops sending poses for a second around a see-through switch, so follow the position too.
	const bool use_accel = hmd->have_gravity_correction && slam_jump_expected(hmd);

	// Predict forward using dead reckoning
	if (!t_apply_dead_reckoning(                            //
	        hmd->ff_gyro,                                   //
	        use_accel ? hmd->ff_accel : NULL,               //
	        use_accel ? &hmd->gravity_correction : NULL,    //
	        at_timestamp_ns,                                //
	        &latest_relation,                               //
	        latest_relation_ts,                             //
	        out_relation)) {
		// If dead reckoning fails, return the latest SLAM pose
		*out_relation = latest_relation;
	}
}

static xrt_result_t
psvr2_hmd_get_tracked_pose(struct xrt_device *xdev,
                           enum xrt_input_name name,
                           int64_t at_timestamp_ns,
                           struct xrt_space_relation *out_relation)
{
	struct psvr2_hmd *hmd = psvr2_hmd(xdev);

	switch (name) {
	case XRT_INPUT_GENERIC_HEAD_POSE:
	case XRT_INPUT_GENERIC_EYE_GAZE_POSE: break;
	default: PSVR2_ERROR(hmd, "unknown input name"); return XRT_ERROR_INPUT_UNSUPPORTED;
	}

	os_mutex_lock(&hmd->data_lock);

	if (hmd->timestamp_samples < TIMESTAMP_SAMPLES) {
		os_mutex_unlock(&hmd->data_lock);
		*out_relation = (struct xrt_space_relation)XRT_SPACE_RELATION_ZERO;
		return XRT_SUCCESS;
	}

	timepoint_ns prediction_ns_hw = at_timestamp_ns - hmd->hw2mono_vts;

	struct xrt_relation_chain chain = {0};

	// Push the eye pose before the head pose if required, so that we're returning the gaze relative to the head
	if (name == XRT_INPUT_GENERIC_EYE_GAZE_POSE) {
		m_relation_history_get(hmd->et_data.gaze_relation_history, prediction_ns_hw,
		                       m_relation_chain_reserve(&chain));
	}

	// Push the SLAM->head offset
	m_relation_chain_push_pose(&chain, &hmd->T_imu_head);

	// Push the normal head pose
	hmd_get_raw_tracker_pose(hmd, prediction_ns_hw, m_relation_chain_reserve(&chain));

	os_mutex_unlock(&hmd->data_lock);

	// Resolve the final relation
	m_relation_chain_resolve(&chain, out_relation);

	return XRT_SUCCESS;
}

static xrt_result_t
psvr2_get_presence(struct xrt_device *xdev, bool *presence)
{
	struct psvr2_hmd *hmd = psvr2_hmd(xdev);

	os_mutex_lock(&hmd->data_lock);
	int32_t value = hmd->proximity_sensor;
	os_mutex_unlock(&hmd->data_lock);

	*presence = value;

	return XRT_SUCCESS;
}

static xrt_result_t
psvr2_hmd_get_view_poses(struct xrt_device *xdev,
                         const struct xrt_vec3 *default_eye_relation,
                         int64_t at_timestamp_ns,
                         enum xrt_view_type view_type,
                         uint32_t view_count,
                         struct xrt_space_relation *out_head_relation,
                         struct xrt_fov *out_fovs,
                         struct xrt_pose *out_poses)
{
	struct psvr2_hmd *hmd = psvr2_hmd(xdev);

	os_mutex_lock(&hmd->data_lock);
	if (hmd->ipd_updated) {
		hmd->info.lens_horizontal_separation_meters = hmd->ipd_mm / 1000.0;
		PSVR2_DEBUG(hmd, "IPD updated to %u mm", hmd->ipd_mm);
		hmd->ipd_updated = false;
	}
	os_mutex_unlock(&hmd->data_lock);

	struct xrt_vec3 eye_relation = *default_eye_relation;
	eye_relation.x = hmd->info.lens_horizontal_separation_meters;

	return u_device_get_view_poses(xdev, &eye_relation, at_timestamp_ns, view_type, view_count, out_head_relation,
	                               out_fovs, out_poses);
}

void
process_imu_record(struct psvr2_hmd *hmd, size_t index, struct imu_usb_record *in, timepoint_ns estimated_sample_time)
{
	struct imu_record imu_data;

	imu_data.vts_us = __le32_to_cpu(in->vts_us);
	for (int i = 0; i < 3; i++) {
		imu_data.accel[i] = __le16_to_cpu(in->accel[i]);
		imu_data.gyro[i] = __le16_to_cpu(in->gyro[i]);
	}
	imu_data.dp_frame_cnt = __le16_to_cpu(in->dp_frame_cnt);
	imu_data.dp_line_cnt = __le16_to_cpu(in->dp_line_cnt);
	imu_data.imu_ts_us = __le16_to_cpu(in->imu_ts_us);
	imu_data.status = __le16_to_cpu(in->status);

	PSVR2_TRACE(hmd,
	            "Record #%d: TS %u vts %u "
	            "accel { %d, %d, %d } gyro { %d, %d, %d } "
	            "dp_frame_cnt %u dp_line_cnt %u status %u",
	            (int)index, imu_data.imu_ts_us, imu_data.vts_us, imu_data.accel[0], imu_data.accel[1],
	            imu_data.accel[2], imu_data.gyro[0], imu_data.gyro[1], imu_data.gyro[2], imu_data.dp_frame_cnt,
	            imu_data.dp_line_cnt, imu_data.status);

	uint32_t last_imu_vts_us = hmd->last_imu_vts_us;
	uint32_t last_imu_ts = hmd->last_imu_ts;

	hmd->last_imu_vts_us = imu_data.vts_us; /* Last VTS timestamp */
	hmd->last_imu_ts = imu_data.imu_ts_us;

	hmd->last_gyro.x = -DEG_TO_RAD(imu_data.gyro[1] * GYRO_SCALE);
	hmd->last_gyro.y = DEG_TO_RAD(imu_data.gyro[2] * GYRO_SCALE);
	hmd->last_gyro.z = -DEG_TO_RAD(imu_data.gyro[0] * GYRO_SCALE);

	hmd->last_accel.x = -imu_data.accel[1] * ACCEL_SCALE;
	hmd->last_accel.y = imu_data.accel[2] * ACCEL_SCALE;
	hmd->last_accel.z = -imu_data.accel[0] * ACCEL_SCALE;

	// @note Overflow expected and fine, since this is an unsigned subtraction
	uint32_t imu_vts_delta_us = imu_data.vts_us - last_imu_vts_us;
	uint16_t imu_delta_us = imu_data.imu_ts_us - last_imu_ts;

	hmd->last_imu_vts_ns += (timepoint_ns)imu_vts_delta_us * U_TIME_1US_IN_NS;
	hmd->last_imu_ns += (timepoint_ns)imu_delta_us * U_TIME_1US_IN_NS;

	const timepoint_ns now_vts = hmd->last_imu_vts_ns;
	const timepoint_ns now_imu = hmd->last_imu_ns;

	m_clock_offset_a2b(IMU_FREQ, now_vts, estimated_sample_time, &hmd->hw2mono_vts);
	m_clock_offset_a2b(IMU_FREQ, now_imu, estimated_sample_time, &hmd->hw2mono_imu);
	if (hmd->lighthouse_sync != NULL) {
		psvr2_lighthouse_sync_push_clock(hmd->lighthouse_sync, hmd->hw2mono_vts);
	}

	if (hmd->timestamp_samples < TIMESTAMP_SAMPLES) {
		hmd->timestamp_samples++;
	}

	struct xrt_imu_sample sample = {
	    .timestamp_ns = hmd->last_imu_vts_ns,
	    .accel_m_s2 = {hmd->last_accel.x, hmd->last_accel.y, hmd->last_accel.z},
	    .gyro_rad_secs = {hmd->last_gyro.x, hmd->last_gyro.y, hmd->last_gyro.z},
	};

	m_ff_vec3_f32_push(hmd->ff_gyro, &hmd->last_gyro, sample.timestamp_ns);
	m_ff_vec3_f32_push(hmd->ff_accel, &hmd->last_accel, sample.timestamp_ns);
}

static void
process_status_report(struct psvr2_hmd *hmd, uint8_t *buf, int bytes_read, timepoint_ns received_ns)
{
	struct status_record_hdr *hdr = (struct status_record_hdr *)buf;

	hmd->dprx_status = hdr->dprx_status;
	hmd->proximity_sensor = hdr->prox_sensor_flag;
	hmd->function_button = hdr->function_button;
	psvr2_see_through_handle_status(hmd, hdr->function_button != 0, hdr->prox_sensor_flag != 0);

	hmd->ipd_updated |= (hmd->ipd_mm != hdr->ipd_dial_mm);
	hmd->ipd_mm = hdr->ipd_dial_mm;

	size_t i = 0;
	uint8_t *cur = buf + sizeof(struct status_record_hdr);
	uint8_t *end = buf + bytes_read;
	size_t num_imu_samples = (size_t)(end - cur) / sizeof(struct imu_usb_record);
	while (cur < end && i < num_imu_samples) {
		struct imu_usb_record imu;
		memcpy(&imu, cur, sizeof(struct imu_usb_record));

		process_imu_record(hmd, i, &imu, received_ns - (num_imu_samples - 1 - i) * IMU_PERIOD_NS);

		cur += sizeof(struct imu_usb_record);
		i++;
	}
}

bool
psvr2_usb_xfer_continue(struct libusb_transfer *xfer, const char *type)
{
	struct psvr2_hmd *hmd = xfer->user_data;

	/* A completion already queued when shutdown begins must not be
	 * resubmitted while the event thread drains cancellation callbacks. */
	os_thread_helper_lock(&hmd->usb_thread);
	bool stopping = hmd->usb_complete != 0;
	os_thread_helper_unlock(&hmd->usb_thread);
	if (stopping && xfer->status == LIBUSB_TRANSFER_COMPLETED) {
		os_thread_helper_lock(&hmd->usb_thread);
		hmd->usb_active_xfers--;
		os_thread_helper_signal_locked(&hmd->usb_thread);
		os_thread_helper_unlock(&hmd->usb_thread);
		return false;
	}

	switch (xfer->status) {
	case LIBUSB_TRANSFER_OVERFLOW:
		PSVR2_ERROR(hmd, "%s xfer returned overflow!", type);
		/* Fall through */
	case LIBUSB_TRANSFER_ERROR:
	case LIBUSB_TRANSFER_TIMED_OUT:
	case LIBUSB_TRANSFER_CANCELLED:
	case LIBUSB_TRANSFER_STALL:
	case LIBUSB_TRANSFER_NO_DEVICE:
		os_thread_helper_lock(&hmd->usb_thread);
		hmd->usb_active_xfers--;
		os_thread_helper_signal_locked(&hmd->usb_thread);
		os_thread_helper_unlock(&hmd->usb_thread);
		PSVR2_TRACE(hmd, "%s xfer is aborting with status %d", type, xfer->status);
		return false;

	case LIBUSB_TRANSFER_COMPLETED: break;
	}

	return true;
}

/* A failed resubmission has no subsequent completion callback. */
void
psvr2_usb_resubmit(struct libusb_transfer *xfer)
{
	struct psvr2_hmd *hmd = xfer->user_data;
	int ret = libusb_submit_transfer(xfer);
	if (ret < 0) {
		PSVR2_ERROR(hmd, "USB transfer resubmission failed: %d", ret);
		os_thread_helper_lock(&hmd->usb_thread);
		hmd->usb_active_xfers--;
		os_thread_helper_signal_locked(&hmd->usb_thread);
		os_thread_helper_unlock(&hmd->usb_thread);
	}
}

/*
 * First submission of a transfer. The lock makes a callback that fires at once
 * wait until the transfer is counted. Never hold it across a synchronous libusb
 * call: while it waits, callbacks run on that or the event thread and take it too.
 */
int
psvr2_usb_submit(struct psvr2_hmd *hmd, struct libusb_transfer *xfer)
{
	os_thread_helper_lock(&hmd->usb_thread);
	int ret = libusb_submit_transfer(xfer);
	if (ret >= 0) {
		hmd->usb_active_xfers++;
	}
	os_thread_helper_unlock(&hmd->usb_thread);
	return ret;
}

static void LIBUSB_CALL
status_xfer_cb(struct libusb_transfer *xfer)
{
	DRV_TRACE_MARKER();

	if (!psvr2_usb_xfer_continue(xfer, "Status")) {
		return;
	}

	timepoint_ns received_ns = os_monotonic_get_ns();

	/* handle status packet */
	struct psvr2_hmd *hmd = xfer->user_data;
	os_mutex_lock(&hmd->data_lock);
	if ((size_t)xfer->actual_length >= sizeof(struct status_record_hdr)) {
		PSVR2_TRACE(hmd, "Status - %d bytes", xfer->actual_length);
		PSVR2_TRACE_HEX(hmd, xfer->buffer, xfer->actual_length);

		process_status_report(hmd, xfer->buffer, xfer->actual_length, received_ns);
	}

	psvr2_usb_resubmit(xfer);
	os_mutex_unlock(&hmd->data_lock);
}

static bool
write_pgm(const char *path, uint32_t width, uint32_t height, const uint8_t *data, size_t stride)
{
	FILE *file = fopen(path, "wb");
	if (file == NULL) {
		return false;
	}

	if (fprintf(file, "P5\n%u %u\n255\n", width, height) < 0) {
		fclose(file);
		return false;
	}

	for (uint32_t y = 0; y < height; y++) {
		if (fwrite(data + y * stride, width, 1, file) != 1) {
			fclose(file);
			return false;
		}
	}

	return fclose(file) == 0;
}

struct psvr2_shared_camera_header
{
	char magic[8];
	uint32_t version;
	uint32_t width;
	uint32_t height;
	uint32_t stride;
	uint32_t format;
	uint32_t header_size;
	uint64_t sequence;
	uint64_t timestamp_ns;
	uint32_t calibration_valid;
	uint32_t calibration_version;
	float intrinsics[2][4];
	double distortion[2][20];
	float head_to_camera[2][16];
	float camera_position[2][4];
	float ipd_m;
	uint8_t reserved[68];
} __attribute__((packed));
static_assert(sizeof(struct psvr2_shared_camera_header) == 640, "bad shared camera header size");

static void
update_shared_camera_calibration(struct psvr2_hmd *hmd)
{
	if (hmd->camera_shared_map == NULL || !hmd->camera_calibration_valid) {
		return;
	}

	struct psvr2_shared_camera_header *header = hmd->camera_shared_map;
	__atomic_store_n(&header->calibration_valid, 0, __ATOMIC_RELEASE);
	header->calibration_version = 1;
	memcpy(header->intrinsics, hmd->camera_intrinsics, sizeof(header->intrinsics));
	memcpy(header->distortion, hmd->camera_distortion, sizeof(header->distortion));

	for (uint32_t eye = 0; eye < 2; eye++) {
		memset(header->head_to_camera[eye], 0, sizeof(header->head_to_camera[eye]));
		memset(header->camera_position[eye], 0, sizeof(header->camera_position[eye]));
		for (uint32_t row = 0; row < 3; row++) {
			for (uint32_t col = 0; col < 3; col++) {
				header->head_to_camera[eye][col * 4 + row] =
				    hmd->camera_head_to_camera[eye][row * 3 + col];
			}
			header->camera_position[eye][row] = hmd->camera_position[eye][row];
		}
		header->head_to_camera[eye][15] = 1.0f;
	}

	__atomic_store_n(&header->calibration_valid, 1, __ATOMIC_RELEASE);
}

/* Reuse an existing same-sized mapping without truncating it. Readers may
 * retain their mappings across a driver restart: O_TRUNC would give them
 * SIGBUS. Keep an exclusive lock for the lifetime of the producer. */
static bool
psvr2_open_shared_stream(struct psvr2_hmd *hmd, const char *path, size_t map_size,
                         const char magic[8], int *out_fd, void **out_map)
{
	int fd = open(path, O_RDWR | O_CREAT | O_CLOEXEC | O_NOFOLLOW, S_IRUSR | S_IWUSR);
	if (fd < 0) {
		PSVR2_WARN(hmd, "Cannot open shared stream '%s': %s", path, strerror(errno));
		return false;
	}
	struct stat st;
	if (flock(fd, LOCK_EX | LOCK_NB) != 0 || fstat(fd, &st) != 0 ||
	    !S_ISREG(st.st_mode) || st.st_uid != geteuid()) {
		PSVR2_WARN(hmd, "Shared stream '%s' is busy or has invalid ownership/type", path);
		close(fd);
		return false;
	}
	if (st.st_size == 0) {
		if (ftruncate(fd, (off_t)map_size) != 0) {
			close(fd);
			return false;
		}
	} else {
		char existing_magic[8];
		if (st.st_size != (off_t)map_size || pread(fd, existing_magic, sizeof(existing_magic), 0) !=
		                                           (ssize_t)sizeof(existing_magic) ||
		    memcmp(existing_magic, magic, sizeof(existing_magic)) != 0) {
			PSVR2_WARN(hmd, "Shared stream '%s' has an incompatible existing layout", path);
			close(fd);
			return false;
		}
	}
	if (fchmod(fd, S_IRUSR | S_IWUSR) != 0) {
		close(fd);
		return false;
	}
	void *map = mmap(NULL, map_size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
	if (map == MAP_FAILED) {
		close(fd);
		return false;
	}
	/* Both stream formats place their aligned sequence counter at byte 32. */
	uint64_t *sequence = (uint64_t *)((uint8_t *)map + 32);
	uint64_t previous = __atomic_load_n(sequence, __ATOMIC_RELAXED);
	__atomic_store_n(sequence, previous | 1u, __ATOMIC_RELAXED);
	__atomic_thread_fence(__ATOMIC_SEQ_CST);
	*out_fd = fd;
	*out_map = map;
	return true;
}

static bool
ensure_shared_camera(struct psvr2_hmd *hmd)
{
	const char *path = psvr2_get_camera_share_path();
	if (path == NULL) {
		return false;
	}
	if (hmd->camera_shared_map != NULL) {
		return true;
	}

	const size_t pixel_size =
	    (PSVR2_CAMERA_BC4_ACTIVE_EYE_WIDTH * 2 / 4) * 8 * (PSVR2_CAMERA_BC4_EYE_HEIGHT / 4);
	const size_t map_size = sizeof(struct psvr2_shared_camera_header) + pixel_size;
	int fd;
	void *map;
	if (!psvr2_open_shared_stream(hmd, path, map_size, "PSVR2CAM", &fd, &map)) {
		return false;
	}

	struct psvr2_shared_camera_header *header = map;
	memcpy(header->magic, "PSVR2CAM", sizeof(header->magic));
	header->version = 2;
	header->width = PSVR2_CAMERA_BC4_ACTIVE_EYE_WIDTH * 2;
	header->height = PSVR2_CAMERA_BC4_EYE_HEIGHT;
	header->stride = (PSVR2_CAMERA_BC4_ACTIVE_EYE_WIDTH * 2 / 4) * 8;
	header->format = 2; // BC4_UNORM_BLOCK.
	header->header_size = sizeof(*header);
	header->timestamp_ns = 0;
	header->calibration_valid = 0;
	header->calibration_version = 0;
	header->ipd_m = hmd->ipd_mm / 1000.0f;

	hmd->camera_shared_fd = fd;
	hmd->camera_shared_map = map;
	hmd->camera_shared_map_size = map_size;
	update_shared_camera_calibration(hmd);
	__atomic_store_n(&header->sequence, 0, __ATOMIC_RELEASE);
	PSVR2_INFO(hmd, "Publishing PSVR2 stereo camera frames to '%s'", path);
	return true;
}

static timepoint_ns
camera_frame_timestamp(struct psvr2_hmd *hmd, const uint8_t *buffer, timepoint_ns received_ns)
{
	const struct camera_usb_record_header *camera_header =
	    (const struct camera_usb_record_header *)buffer;
	const uint32_t camera_vts_us = __le32_to_cpu(camera_header->vts_us);
	timepoint_ns timestamp = received_ns;

	os_mutex_lock(&hmd->data_lock);
	if (hmd->timestamp_samples >= TIMESTAMP_SAMPLES) {
		const int32_t delta_us = (int32_t)(camera_vts_us - hmd->last_imu_vts_us);
		timestamp = hmd->last_imu_vts_ns + (time_duration_ns)delta_us * U_TIME_1US_IN_NS +
		            hmd->hw2mono_vts;
	}
	os_mutex_unlock(&hmd->data_lock);

	if (timestamp > received_ns || received_ns - timestamp > U_TIME_1S_IN_NS) {
		PSVR2_WARN(hmd, "Invalid camera VTS timestamp, using USB completion time");
		return received_ns;
	}
	return timestamp;
}

static void
publish_bc4_buffer(struct psvr2_hmd *hmd, const uint8_t *buffer, timepoint_ns timestamp)
{
	if (!ensure_shared_camera(hmd)) {
		return;
	}

	struct psvr2_shared_camera_header *header = hmd->camera_shared_map;
	uint8_t *pixels = (uint8_t *)hmd->camera_shared_map + header->header_size;
	uint64_t sequence = __atomic_load_n(&header->sequence, __ATOMIC_RELAXED);

	__atomic_store_n(&header->sequence, sequence + 1, __ATOMIC_RELAXED);
	/* Publish the in-progress marker before touching frame bytes. */
	__atomic_thread_fence(__ATOMIC_SEQ_CST);
	const size_t source_eye_stride = (PSVR2_CAMERA_BC4_STORED_EYE_WIDTH / 4) * 8;
	const size_t source_eye_size = source_eye_stride * (PSVR2_CAMERA_BC4_EYE_HEIGHT / 4);
	const size_t active_eye_stride = (PSVR2_CAMERA_BC4_ACTIVE_EYE_WIDTH / 4) * 8;
	const uint8_t *source = buffer + PSVR2_CAMERA_HEADER_SIZE;
	for (uint32_t block_y = 0; block_y < PSVR2_CAMERA_BC4_EYE_HEIGHT / 4; block_y++) {
		uint8_t *dest = pixels + block_y * header->stride;
		memcpy(dest, source + block_y * source_eye_stride, active_eye_stride);
		memcpy(dest + active_eye_stride, source + source_eye_size + block_y * source_eye_stride,
		       active_eye_stride);
	}
	header->timestamp_ns = timestamp;
	header->ipd_m = hmd->ipd_mm / 1000.0f;
	__atomic_store_n(&header->sequence, sequence + 2, __ATOMIC_RELEASE);
}

static void
capture_decoded_bc4_frame(struct psvr2_hmd *hmd,
                          const uint8_t *header_data,
                          struct xrt_frame *left,
                          struct xrt_frame *right)
{
	const char *capture_dir = debug_get_option_psvr2_camera_capture_dir();
	if (capture_dir == NULL || hmd->camera_capture_done) {
		return;
	}

	hmd->camera_capture_done = true;
	const uint32_t eye_width = PSVR2_CAMERA_BC4_ACTIVE_EYE_WIDTH;
	const uint32_t height = PSVR2_CAMERA_BC4_EYE_HEIGHT;
	const uint32_t stereo_width = eye_width * 2;
	uint8_t *stereo = malloc(stereo_width * height);
	char path[2048];

	bool stereo_ok = stereo != NULL;
	if (stereo != NULL) {
		for (uint32_t y = 0; y < height; y++) {
			uint8_t *dest = stereo + y * stereo_width;
			memcpy(dest, left->data + y * left->stride, eye_width);
			memcpy(dest + eye_width, right->data + y * right->stride, eye_width);
		}
		snprintf(path, sizeof(path), "%s/psvr2-bc4-stereo.pgm", capture_dir);
		stereo_ok = write_pgm(path, stereo_width, height, stereo, stereo_width);
		free(stereo);
	}

	snprintf(path, sizeof(path), "%s/psvr2-bc4-left.pgm", capture_dir);
	bool left_ok = write_pgm(path, eye_width, height, left->data, left->stride);
	snprintf(path, sizeof(path), "%s/psvr2-bc4-right.pgm", capture_dir);
	bool right_ok = write_pgm(path, eye_width, height, right->data, right->stride);

	snprintf(path, sizeof(path), "%s/psvr2-bc4-header.bin", capture_dir);
	FILE *header = fopen(path, "wb");
	bool header_ok = false;
	if (header != NULL) {
		header_ok = fwrite(header_data, PSVR2_CAMERA_HEADER_SIZE, 1, header) == 1;
		header_ok = fclose(header) == 0 && header_ok;
	}

	if (stereo_ok && left_ok && right_ok && header_ok) {
		PSVR2_INFO(hmd, "Captured one decoded 1016x1016 BC4 stereo frame in '%s'", capture_dir);
	} else {
		PSVR2_ERROR(hmd, "Failed to write complete BC4 camera capture in '%s'", capture_dir);
	}
}

/*
 * Experimental raw gaze-image exporter, only active when explicitly configured.
 * The modified SteamVR driver routes VI type 6 to the Toolkit gaze buffer;
 * the Toolkit Baballonia module reads 400x200 bytes after a 256-byte header.
 * Other VI record types must not be treated as eye images. Live device
 * behavior, pixel interpretation and simultaneous passthrough remain unverified.
 * The shared-memory header has no native pointers and no SIMD instructions.
 */
static bool
ensure_gaze_image_shared(struct psvr2_hmd *hmd)
{
    const char *path = debug_get_option_psvr2_gaze_share_path();
    if (path == NULL || path[0] == 0) {
        return false;
    }
    if (hmd->gaze_image_shared_map != NULL) {
        return true;
    }
    const size_t map_size = sizeof(struct psvr2_gaze_shared_header) + PSVR2_GAZE_IMAGE_XFER_SIZE;
    int fd;
    void *map;
    if (!psvr2_open_shared_stream(hmd, path, map_size, "PSVR2GZ0", &fd, &map)) {
        return false;
    }
    struct psvr2_gaze_shared_header *header = map;
    memcpy(header->magic, "PSVR2GZ0", sizeof(header->magic));
    header->version = 1;
    header->header_size = sizeof(*header);
    header->width = PSVR2_GAZE_IMAGE_WIDTH;
    header->height = PSVR2_GAZE_IMAGE_HEIGHT;
    header->frame_size = PSVR2_GAZE_IMAGE_XFER_SIZE;
    header->pixels_offset = PSVR2_GAZE_IMAGE_HEADER_SIZE;
    hmd->gaze_image_shared_fd = fd;
    hmd->gaze_image_shared_map = map;
    hmd->gaze_image_shared_map_size = map_size;
    header->timestamp_ns = 0;
    __atomic_store_n(&header->sequence, 0, __ATOMIC_RELEASE);
    PSVR2_INFO(hmd, "Publishing VI gaze image frames to '%s'", path);
    return true;
}

static void
publish_gaze_image(struct psvr2_hmd *hmd, const uint8_t *buffer, size_t length)
{
    /* Type is a little-endian 16-bit field at offset 0x10. Require the
     * entire image region actually received, even if the USB transfer or
     * Toolkit ring buffer has a larger capacity. */
    if (length < PSVR2_GAZE_IMAGE_XFER_SIZE || buffer[0] != 'V' || buffer[1] != 'I' ||
        buffer[0x10] != 6 || buffer[0x11] != 0) {
        return;
    }
    if (!ensure_gaze_image_shared(hmd)) {
        return;
    }
    struct psvr2_gaze_shared_header *header = hmd->gaze_image_shared_map;
    const uint64_t sequence = __atomic_load_n(&header->sequence, __ATOMIC_RELAXED);
    __atomic_store_n(&header->sequence, sequence + 1, __ATOMIC_RELAXED);
	/* Publish the in-progress marker before touching frame bytes. */
	__atomic_thread_fence(__ATOMIC_SEQ_CST);
    memcpy((uint8_t *)header + sizeof(*header), buffer, PSVR2_GAZE_IMAGE_XFER_SIZE);
    header->timestamp_ns = os_monotonic_get_ns();
    __atomic_store_n(&header->sequence, sequence + 2, __ATOMIC_RELEASE);
}

static void
process_bc4_frame(struct psvr2_hmd *hmd, const uint8_t *buffer, timepoint_ns received_ns)
{
	const uint32_t active_width = PSVR2_CAMERA_BC4_ACTIVE_EYE_WIDTH;
	const uint32_t stored_width = PSVR2_CAMERA_BC4_STORED_EYE_WIDTH;
	const uint32_t height = PSVR2_CAMERA_BC4_EYE_HEIGHT;
	const size_t source_eye_stride = (stored_width / 4) * 8;
	const size_t source_eye_size = source_eye_stride * (height / 4);
	const size_t active_stride = (active_width / 4) * 8;
	const uint8_t *source = buffer + PSVR2_CAMERA_HEADER_SIZE;
	const struct camera_usb_record_header *camera_header = (const struct camera_usb_record_header *)buffer;
	timepoint_ns timestamp = camera_frame_timestamp(hmd, buffer, received_ns);

	PSVR2_DEBUG(hmd, "Camera frame %" PRIu32 " transport age %.3f ms",
	            __le32_to_cpu(camera_header->frame_sequence), (double)(received_ns - timestamp) / 1000000.0);

	if (psvr2_get_camera_share_path() != NULL) {
		publish_bc4_buffer(hmd, buffer, timestamp);
	}

	bool need_left = u_sink_debug_is_active(&hmd->debug_sinks[2]) ||
	                 debug_get_option_psvr2_camera_capture_dir() != NULL;
	bool need_right = u_sink_debug_is_active(&hmd->debug_sinks[3]) ||
	                  debug_get_option_psvr2_camera_capture_dir() != NULL;
	if (!need_left && !need_right) {
		return;
	}

	struct xrt_frame *left_bc4 = NULL;
	struct xrt_frame *right_bc4 = NULL;
	if (need_left) {
		u_frame_create_one_off(XRT_FORMAT_BC4, active_width, height, &left_bc4);
	}
	if (need_right) {
		u_frame_create_one_off(XRT_FORMAT_BC4, active_width, height, &right_bc4);
	}

	for (uint32_t block_y = 0; block_y < height / 4; block_y++) {
		const uint8_t *left_row = source + block_y * source_eye_stride;
		const uint8_t *right_row = source + source_eye_size + block_y * source_eye_stride;
		if (left_bc4 != NULL) {
			memcpy(left_bc4->data + block_y * left_bc4->stride, left_row, active_stride);
		}
		if (right_bc4 != NULL) {
			memcpy(right_bc4->data + block_y * right_bc4->stride, right_row, active_stride);
		}
	}
	if (left_bc4 != NULL) {
		left_bc4->timestamp = timestamp;
	}
	if (right_bc4 != NULL) {
		right_bc4->timestamp = timestamp;
	}

	if (left_bc4 != NULL && u_sink_debug_is_active(&hmd->debug_sinks[2])) {
		u_sink_debug_push_frame(&hmd->debug_sinks[2], left_bc4);
	}
	if (right_bc4 != NULL && u_sink_debug_is_active(&hmd->debug_sinks[3])) {
		u_sink_debug_push_frame(&hmd->debug_sinks[3], right_bc4);
	}

	if (left_bc4 != NULL && right_bc4 != NULL && debug_get_option_psvr2_camera_capture_dir() != NULL) {
		struct xrt_frame *left = NULL;
		struct xrt_frame *right = NULL;
		if (u_frame_create_from_bc4(left_bc4, &left) && u_frame_create_from_bc4(right_bc4, &right)) {
			capture_decoded_bc4_frame(hmd, buffer, left, right);
		} else {
			PSVR2_ERROR(hmd, "Failed to decode PSVR2 BC4 camera frame");
		}
		xrt_frame_reference(&left, NULL);
		xrt_frame_reference(&right, NULL);
	}

	xrt_frame_reference(&left_bc4, NULL);
	xrt_frame_reference(&right_bc4, NULL);
}

/* Opt-in diagnostic: preserve the first type-6 VI record for format
 * analysis. Do not infer dimensions or expose it to a face-tracking app. */
static void
capture_vi_record_once(struct psvr2_hmd *hmd, const uint8_t *buffer, size_t length)
{
	const char *path = debug_get_option_psvr2_vi_capture_path();
	if (path == NULL || path[0] == 0 || hmd->vi_capture_attempted ||
	    length < 256u || length > 0x200100u || buffer[0] != 'V' || buffer[1] != 'I' ||
	    buffer[0x10] != 6 || buffer[0x11] != 0) {
		return;
	}
	hmd->vi_capture_attempted = true;
	int fd = open(path, O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC, S_IRUSR | S_IWUSR);
	if (fd < 0) {
		PSVR2_WARN(hmd, "Cannot create VI capture '%s': %s", path, strerror(errno));
		return;
	}
	size_t written = 0;
	while (written < length) {
		ssize_t ret = write(fd, buffer + written, length - written);
		if (ret < 0 && errno == EINTR) {
			continue;
		}
		if (ret <= 0) {
			PSVR2_WARN(hmd, "Failed to write complete VI capture '%s'", path);
			close(fd);
			unlink(path);
			return;
		}
		written += (size_t)ret;
	}
	if (close(fd) != 0) {
		PSVR2_WARN(hmd, "Failed to close VI capture '%s'", path);
		return;
	}
	PSVR2_INFO(hmd, "Saved experimental VI record to '%s'", path);
}

static void LIBUSB_CALL
img_xfer_cb(struct libusb_transfer *xfer)
{
	DRV_TRACE_MARKER();

	if (!psvr2_usb_xfer_continue(xfer, "Camera frame")) {
		return;
	}

	struct psvr2_hmd *hmd = xfer->user_data;
	if (xfer->actual_length > 0) {
		capture_vi_record_once(hmd, xfer->buffer, (size_t)xfer->actual_length);
		if ((size_t)xfer->actual_length >= PSVR2_GAZE_IMAGE_XFER_SIZE) {
			publish_gaze_image(hmd, xfer->buffer, (size_t)xfer->actual_length);
		}
		PSVR2_TRACE(hmd, "Camera frame - %d bytes", xfer->actual_length);
		PSVR2_TRACE_HEX(hmd, xfer->buffer, MIN(256, xfer->actual_length));

		if (xfer->actual_length == USB_CAM_MODE10_XFER_SIZE &&
		    hmd->camera_mode == PSVR2_CAMERA_MODE_BOTTOM_SBS_BC4) {
			/* The original driver rejects camera records without the VI magic. */
			if (xfer->buffer[0] == 'V' && xfer->buffer[1] == 'I') {
				process_bc4_frame(hmd, xfer->buffer, os_monotonic_get_ns());
			} else {
				PSVR2_WARN(hmd, "Ignoring camera record with invalid VI signature");
			}
		} else if (xfer->actual_length == USB_CAM_MODE10_XFER_SIZE) {
			for (int d = 0; d < 3; d++) {
				if (u_sink_debug_is_active(&hmd->debug_sinks[d])) {
					struct xrt_frame *xf = NULL;

					int w = 254, h = 508, stride = 256, offset, size_pp;
					if (d == 0) {
						offset = d;
						size_pp = 2;
						u_frame_create_one_off(XRT_FORMAT_L8, stride * 2, h, &xf);
					} else if (d == 1 || d == 2) {
						offset = (d == 1) ? 2 : 5;
						size_pp = 3;
						u_frame_create_one_off(XRT_FORMAT_R8G8B8, stride, h, &xf);
					}

					uint8_t *src = xfer->buffer + 256;
					uint8_t *dest = xf->data;
					for (int y = 0; y < h; y++) {
						int x;

						for (x = 0; x < w; x++) {
							for (int i = 0; i < size_pp; i++) {
								*dest++ = src[offset + i];
							}
							src += 8;
						}
						src += 16; /* Skip 16-bytes at the end of each line */
						           /* Skip output padding pixels */
						while (x++ < stride) {
							for (int i = 0; i < size_pp; i++) {
								*dest++ = 0;
							}
						}
					}
					xf->timestamp = os_monotonic_get_ns();
					u_sink_debug_push_frame(&hmd->debug_sinks[d], xf);
					xrt_frame_reference(&xf, NULL);
				}
			}
			} else if (xfer->actual_length == USB_CAM_MODE1_XFER_SIZE) {
				if (u_sink_debug_is_active(&hmd->debug_sinks[3])) {

				struct xrt_frame *xf = NULL;
				u_frame_create_one_off(XRT_FORMAT_L8, 1280, 640, &xf);

				uint8_t *src = xfer->buffer + 256;
				uint8_t *dest = xf->data;
				memcpy(dest, src, 640 * 1280);
				xf->timestamp = os_monotonic_get_ns();
				u_sink_debug_push_frame(&hmd->debug_sinks[3], xf);
				xrt_frame_reference(&xf, NULL);
			}
		}
	}

	os_mutex_lock(&hmd->data_lock);
	psvr2_usb_resubmit(xfer);
	os_mutex_unlock(&hmd->data_lock);
}

static void
log_slam_pose(struct psvr2_hmd *hmd, const char *when, timepoint_ns now_ns)
{
	const struct xrt_pose *raw = &hmd->last_slam_pose;
	const struct xrt_pose *out = &hmd->pose;
	PSVR2_DEBUG(hmd,
	            "Pose %s see-through switch: %.1f ms since switch, pose vts %.3f ms, IMU vts %.3f ms, "
	            "raw pos (%.4f %.4f %.4f) quat xyzw (%.4f %.4f %.4f %.4f), "
	            "corrected pos (%.4f %.4f %.4f) quat xyzw (%.4f %.4f %.4f %.4f)",
	            when, (double)(now_ns - hmd->slam_switch_ns) / 1e6, (double)hmd->last_slam_vts_ns / 1e6,
	            (double)hmd->last_imu_vts_ns / 1e6, raw->position.x, raw->position.y, raw->position.z,
	            raw->orientation.x, raw->orientation.y, raw->orientation.z, raw->orientation.w, out->position.x,
	            out->position.y, out->position.z, out->orientation.x, out->orientation.y, out->orientation.z,
	            out->orientation.w);
}

/*!
 * Finds what to add to the accelerometer, turned to the world, to get only movement.
 *
 * Compares it with how the poses changed speed in the half second before
 * @p end_ns, so that the accelerometer's own error is removed as well.
 */
static bool
estimate_gravity_correction(struct psvr2_hmd *hmd, timepoint_ns end_ns, struct xrt_vec3 *out_correction)
{
	const timepoint_ns start_ns = end_ns - GRAVITY_WINDOW_NS;
	if (start_ns - GRAVITY_SPEED_NS <= hmd->slam_aligned_vts_ns) {
		return false; // The poses are not from one stretch of tracking.
	}

	const timepoint_ns times_ns[4] = {start_ns - GRAVITY_SPEED_NS, start_ns, end_ns - GRAVITY_SPEED_NS, end_ns};
	struct xrt_space_relation rels[4];
	for (int i = 0; i < 4; i++) {
		enum m_relation_history_result result =
		    m_relation_history_get(hmd->slam_relation_history, times_ns[i], &rels[i]);
		if (result != M_RELATION_HISTORY_RESULT_EXACT && result != M_RELATION_HISTORY_RESULT_INTERPOLATED) {
			return false;
		}
	}
	const float speed_s = (float)time_ns_to_s(GRAVITY_SPEED_NS);
	const struct xrt_vec3 before = m_vec3_sub(rels[1].pose.position, rels[0].pose.position);
	const struct xrt_vec3 after = m_vec3_sub(rels[3].pose.position, rels[2].pose.position);
	const struct xrt_vec3 moved_accel =
	    m_vec3_mul_scalar(m_vec3_sub(after, before), 1.0f / (speed_s * (float)time_ns_to_s(GRAVITY_WINDOW_NS)));

	// The speeds are from the middle of their intervals, so look at the time between those.
	const timepoint_ns step_ns = GRAVITY_WINDOW_NS / GRAVITY_STEPS;
	struct xrt_vec3 measured = XRT_VEC3_ZERO;
	for (int i = 0; i < GRAVITY_STEPS; i++) {
		const timepoint_ns from_ns = start_ns - GRAVITY_SPEED_NS / 2 + i * step_ns;
		struct xrt_vec3 accel;
		struct xrt_space_relation rel;
		if (m_ff_vec3_f32_filter(hmd->ff_accel, from_ns, from_ns + step_ns, &accel) == 0) {
			return false;
		}
		m_relation_history_get(hmd->slam_relation_history, from_ns + step_ns / 2, &rel);
		math_quat_rotate_vec3(&rel.pose.orientation, &accel, &accel);
		measured = m_vec3_add(measured, m_vec3_mul_scalar(accel, 1.0f / GRAVITY_STEPS));
	}

	const struct xrt_vec3 correction = m_vec3_sub(moved_accel, measured);
	const struct xrt_vec3 error = {correction.x, correction.y + (float)MATH_GRAVITY_M_S2, correction.z};
	if (!(m_vec3_len(error) < 1.0f)) {
		PSVR2_WARN(hmd, "Not following movement across a see-through switch, gravity looks like (%.2f %.2f %.2f)",
		           correction.x, correction.y, correction.z);
		return false;
	}
	*out_correction = correction;
	return true;
}

/*!
 * Logs how well the accelerometer would have followed the head across a gap
 * that just ended, using a stretch where the true poses are known.
 */
static void
log_carry_check(struct psvr2_hmd *hmd, timepoint_ns now_vts_ns, const struct xrt_pose *now)
{
	const timepoint_ns base_ns = now_vts_ns - CARRY_CHECK_NS;
	struct xrt_vec3 correction;
	struct xrt_space_relation base;
	struct xrt_space_relation carried;
	if (!estimate_gravity_correction(hmd, base_ns, &correction)) {
		return;
	}
	m_relation_history_get(hmd->slam_relation_history, base_ns, &base);
	if (!t_apply_dead_reckoning(hmd->ff_gyro, hmd->ff_accel, &correction, now_vts_ns, &base, base_ns, &carried)) {
		return;
	}
	PSVR2_DEBUG(hmd, "Last %.1f s before the switch: moved %.3f m, following it with the IMU would be %.3f m off",
	            time_ns_to_s(CARRY_CHECK_NS), m_vec3_len(m_vec3_sub(now->position, base.pose.position)),
	            m_vec3_len(m_vec3_sub(now->position, carried.pose.position)));
}

void
psvr2_expect_slam_jump(struct psvr2_hmd *hmd, bool about_to_switch)
{
	os_mutex_lock(&hmd->data_lock);
	const timepoint_ns now_ns = os_monotonic_get_ns();
	hmd->slam_jump_expected_until_ns = now_ns + SLAM_JUMP_WINDOW_NS;
	if (about_to_switch) {
		hmd->slam_switch_ns = now_ns;
		hmd->slam_log_poses_left = SLAM_LOG_POSES;
		log_slam_pose(hmd, "before", now_ns);

		timepoint_ns latest_ns;
		struct xrt_space_relation latest;
		if (m_relation_history_get_latest(hmd->slam_relation_history, &latest_ns, &latest)) {
			// Too soon after another switch there is no new estimate, but the old one still holds.
			if (estimate_gravity_correction(hmd, latest_ns, &hmd->gravity_correction)) {
				hmd->have_gravity_correction = true;
			}
			log_carry_check(hmd, latest_ns, &latest.pose);
		}
	}
	os_mutex_unlock(&hmd->data_lock);
}

/*!
 * Moves hmd->pose back to the origin applications know, data_lock must be held.
 *
 * Jumps are only hidden around a see-through switch. At other times they are
 * the headset correcting its own tracking.
 */
static void
align_slam_pose(struct psvr2_hmd *hmd, timepoint_ns vts_ns)
{
	timepoint_ns last_ns;
	struct xrt_space_relation last;
	const timepoint_ns now_ns = os_monotonic_get_ns();
	if (slam_jump_expected(hmd) &&
	    m_relation_history_get_latest(hmd->slam_relation_history, &last_ns, &last) && vts_ns > last_ns) {
		// The IMU follows the head if it moved during a gap.
		struct xrt_space_relation predicted;
		hmd_get_raw_tracker_pose(hmd, vts_ns, &predicted);

		const float dt_s = (float)time_ns_to_s(vts_ns - last_ns);
		float moved_m = 0.0f;
		float turned_rad = 0.0f;
		if (psvr2_slam_align_update(&hmd->slam_align, &predicted.pose, &hmd->pose, dt_s, &moved_m,
		                            &turned_rad)) {
			PSVR2_INFO(hmd,
			           "Hid a tracking jump of %.3f m and %.1f degrees after %.0f ms, in which the head "
			           "moved %.3f m",
			           moved_m, RAD_TO_DEG(turned_rad), dt_s * 1000.0f,
			           m_vec3_len(m_vec3_sub(predicted.pose.position, last.pose.position)));
			hmd->slam_aligned_vts_ns = vts_ns;
			hmd->slam_log_poses_left = SLAM_LOG_POSES;
		}
	}

	hmd->last_slam_received_ns = now_ns;
	hmd->pose = psvr2_slam_align_apply(&hmd->slam_align, &hmd->pose);

	if (hmd->slam_log_poses_left > 0) {
		hmd->slam_log_poses_left--;
		log_slam_pose(hmd, "after", now_ns);
	}
}

static void
process_slam_record(struct psvr2_hmd *hmd, uint8_t *buf, int bytes_read, double callback_s)
{
	struct slam_usb_record slam;
	assert(bytes_read >= (int)sizeof(struct slam_usb_record));
	memcpy(&slam, buf, sizeof(struct slam_usb_record));

	if (slam.unknown1 != 3) {
		PSVR2_TRACE(hmd, "SLAM - unknown1 field was not 3, it was %d", slam.unknown1);
	}
	// assert(usb_data->unknown1 == 3 || usb_data->unknown1 == 0);

	os_mutex_lock(&hmd->data_lock);

	const struct xrt_quat old_pose_orientation = hmd->last_slam_pose.orientation;

	uint32_t last_slam_vts_us = hmd->last_slam_vts_us;
	hmd->last_slam_vts_us = __le32_to_cpu(slam.vts_ts_us);
	timepoint_ns vts_ns = hmd->last_slam_vts_ns +=
	    (timepoint_ns)(hmd->last_slam_vts_us - last_slam_vts_us) * U_TIME_1US_IN_NS;

	//@todo: Manual axis correction should come from calibration somewhere I think
	hmd->last_slam_pose.position.x = __lef32_to_cpu(slam.pos[2]);
	hmd->last_slam_pose.position.y = __lef32_to_cpu(slam.pos[1]);
	hmd->last_slam_pose.position.z = -__lef32_to_cpu(slam.pos[0]);
	hmd->last_slam_pose.orientation.w = __lef32_to_cpu(slam.orient[0]);
	hmd->last_slam_pose.orientation.x = -__lef32_to_cpu(slam.orient[2]);
	hmd->last_slam_pose.orientation.y = -__lef32_to_cpu(slam.orient[1]);
	hmd->last_slam_pose.orientation.z = __lef32_to_cpu(slam.orient[3]);

	// Always choose nearest quaternion to last slam pose. This prevents the motion estimation from thinking the
	// device has rotated nearly 360 degrees when the SLAM tracker gives us the 2nd poled quaternion for the
	// orientation, since it does not appear to do any kind of continuity checking itself.
	if (math_quat_dot(&old_pose_orientation, &hmd->last_slam_pose.orientation) < 0.0f) {
		hmd->last_slam_pose.orientation.w = -hmd->last_slam_pose.orientation.w;
		hmd->last_slam_pose.orientation.x = -hmd->last_slam_pose.orientation.x;
		hmd->last_slam_pose.orientation.y = -hmd->last_slam_pose.orientation.y;
		hmd->last_slam_pose.orientation.z = -hmd->last_slam_pose.orientation.z;
	}

	struct xrt_pose tmp = hmd->slam_correction_pose;
	math_quat_normalize(&tmp.orientation);
	math_quat_rotate(&tmp.orientation, &hmd->last_slam_pose.orientation, &hmd->pose.orientation);
	hmd->pose.position = hmd->last_slam_pose.position;
	math_vec3_accum(&tmp.position, &hmd->pose.position);
	align_slam_pose(hmd, vts_ns);
	os_mutex_unlock(&hmd->data_lock);

	PSVR2_TRACE(hmd, "SLAM - %d leftover bytes", (int)sizeof(slam.remainder));
	PSVR2_TRACE_HEX(hmd, slam.remainder, sizeof(slam.remainder));

	struct xrt_pose_sample pose_sample = {
	    .timestamp_ns = vts_ns,
	    .pose = hmd->pose,
	};

	struct xrt_space_relation relation = {
	    .pose = pose_sample.pose,
	    .relation_flags = (enum xrt_space_relation_flags)(
	        XRT_SPACE_RELATION_ORIENTATION_VALID_BIT | XRT_SPACE_RELATION_POSITION_VALID_BIT |
	        XRT_SPACE_RELATION_ORIENTATION_TRACKED_BIT | XRT_SPACE_RELATION_POSITION_TRACKED_BIT),
	};

	m_relation_history_push_with_motion_estimation(hmd->slam_relation_history, &relation, pose_sample.timestamp_ns);

	if (hmd->lighthouse_sync != NULL) {
		struct xrt_pose head_pose;
		math_pose_transform(&pose_sample.pose, &hmd->T_imu_head, &head_pose);
		psvr2_lighthouse_sync_push_head_pose_at(hmd->lighthouse_sync, &head_pose, vts_ns, callback_s);
	}
}

static void LIBUSB_CALL
slam_xfer_cb(struct libusb_transfer *xfer)
{
	struct psvr2_hmd *hmd = xfer->user_data;
	const double callback_s = psvr2_lighthouse_sync_callback_stamp(hmd->lighthouse_sync);
	DRV_TRACE_MARKER();

	if (!psvr2_usb_xfer_continue(xfer, "SLAM frame")) {
		return;
	}

	if (xfer->actual_length < 0 || xfer->actual_length > xfer->length ||
	    (xfer->actual_length > 0 && !xfer->buffer)) {
		psvr2_lighthouse_sync_drop(hmd->lighthouse_sync, PSVR2_LH_SL_BAD_SIZE);
	} else if (xfer->actual_length == sizeof(struct slam_usb_record)) {
		/* Original driver requires the SL signature before accepting a pose. */
		if (xfer->buffer[0] == 'S' && xfer->buffer[1] == 'L') {
			process_slam_record(hmd, xfer->buffer, xfer->actual_length, callback_s);
		} else {
			psvr2_lighthouse_sync_drop(hmd->lighthouse_sync, PSVR2_LH_SL_BAD_MAGIC);
			PSVR2_WARN(hmd, "Ignoring SLAM record with invalid signature");
		}
	} else {
		psvr2_lighthouse_sync_drop(hmd->lighthouse_sync, xfer->actual_length == 0 ? PSVR2_LH_SL_EMPTY : PSVR2_LH_SL_BAD_SIZE);
	}

	os_mutex_lock(&hmd->data_lock);
	psvr2_usb_resubmit(xfer);
	os_mutex_unlock(&hmd->data_lock);
}

static void LIBUSB_CALL
dump_xfer_cb(struct libusb_transfer *xfer)
{
	DRV_TRACE_MARKER();
	struct psvr2_hmd *hmd = xfer->user_data;
	const char *name = NULL;

	if (xfer == hmd->relocalizer_xfer)
		name = "RP";
	else if (xfer == hmd->vd_xfer)
		name = "VD";
	assert(name != NULL);

	if (!psvr2_usb_xfer_continue(xfer, name)) {
		return;
	}
	const size_t readable = xfer->buffer && xfer->actual_length > 0 && xfer->actual_length <= xfer->length
	                            ? (size_t)xfer->actual_length : 0;
	// An empty completion carries no RP evidence. Still resubmit it below.
	if (xfer == hmd->relocalizer_xfer && xfer->status == LIBUSB_TRANSFER_COMPLETED && xfer->actual_length != 0) {
		const uint64_t ns = os_monotonic_get_ns();
		if (readable == 821120 && xfer->buffer[0] == 'R' && xfer->buffer[1] == 'P' &&
		    ns - hmd->last_rp_probe_ns >= 1000000000ULL) {
			const uint8_t *p = xfer->buffer + 0x30;
			const uint16_t lo = (uint16_t)((uint32_t)p[0] | ((uint32_t)p[1] << 8));
			const uint32_t count = (uint32_t)lo | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
			hmd->last_rp_probe_ns = ns;
			PSVR2_INFO(hmd, "RP health probe: len=%d off0x30_u16=%u off0x30_u32=%u",
			           xfer->actual_length, (unsigned)lo, (unsigned)count);
		}
		// Never pass a readable pointer with an unchecked size. For an impossible
		// negative actual_length use (NULL,1) as a malformed marker (not a byte read).
		const size_t reported = xfer->actual_length > 0 ? (size_t)xfer->actual_length : 1;
		psvr2_lighthouse_sync_push_rp(hmd->lighthouse_sync, readable ? xfer->buffer : NULL, reported, ns);
	}

	if (xfer->actual_length != 0) {
		PSVR2_TRACE(hmd, "%s xfer size %d", name, xfer->actual_length);
		if (readable) {
			PSVR2_TRACE_HEX(hmd, xfer->buffer, readable);
		}
	}

	os_mutex_lock(&hmd->data_lock);
	psvr2_usb_resubmit(xfer);
	os_mutex_unlock(&hmd->data_lock);
}

static void LIBUSB_CALL
ld_xfer_cb(struct libusb_transfer *xfer)
{
	struct psvr2_hmd *hmd = xfer->user_data;
	const double callback_s = psvr2_lighthouse_sync_callback_stamp(hmd->lighthouse_sync);
	DRV_TRACE_MARKER();

	if (!psvr2_usb_xfer_continue(xfer, "LED Detector")) {
		return;
	}

	if (xfer->actual_length < 0 || xfer->actual_length > xfer->length ||
	    (xfer->actual_length > 0 && !xfer->buffer)) {
		psvr2_lighthouse_sync_drop(hmd->lighthouse_sync, PSVR2_LH_LD_BAD_SIZE);
	} else if (hmd->lighthouse_sync != NULL && xfer->actual_length > 0) {
		os_mutex_lock(&hmd->data_lock);
		const bool have_imu = hmd->timestamp_samples >= TIMESTAMP_SAMPLES;
		const uint32_t last_imu_vts_us = hmd->last_imu_vts_us;
		const timepoint_ns last_imu_vts_ns = hmd->last_imu_vts_ns;
		os_mutex_unlock(&hmd->data_lock);

		if (have_imu) {
			psvr2_lighthouse_sync_push_ld_at(hmd->lighthouse_sync, xfer->buffer, (size_t)xfer->actual_length,
			                              last_imu_vts_us, last_imu_vts_ns, callback_s);
		} else {
			psvr2_lighthouse_sync_drop(hmd->lighthouse_sync, PSVR2_LH_LD_NO_IMU);
		}
	} else if (xfer->actual_length == 0) {
		psvr2_lighthouse_sync_drop(hmd->lighthouse_sync, PSVR2_LH_LD_EMPTY);
	}

	os_mutex_lock(&hmd->data_lock);
	psvr2_usb_resubmit(xfer);
	os_mutex_unlock(&hmd->data_lock);
}

struct psvr2_vd_header
{
	uint16_t magic;
	uint16_t packet_size;
	uint32_t length;
	uint16_t entry_count;
	uint8_t reserved[22];
} __attribute__((packed));
static_assert(sizeof(struct psvr2_vd_header) == 0x20, "bad VD header size");

struct psvr2_vd_entry
{
	uint16_t type;
	uint8_t reserved[2];
	uint32_t size;
	uint32_t offset;
} __attribute__((packed));
static_assert(sizeof(struct psvr2_vd_entry) == 12, "bad VD entry size");

struct psvr2_camera_config_wire
{
	uint32_t camera_id;
	uint16_t width;
	uint16_t height;
	float intrinsics[9];
	double distortion[20];
	uint32_t reserved[6];
} __attribute__((packed));
static_assert(sizeof(struct psvr2_camera_config_wire) == 0xe4, "bad camera calibration size");

struct psvr2_camera_transform_wire
{
	uint8_t from_camera;
	uint8_t to_camera;
	uint8_t reserved[2];
	float rotation[9];
	float translation[3];
} __attribute__((packed));
static_assert(sizeof(struct psvr2_camera_transform_wire) == 0x34, "bad camera transform size");

static void
matrix_multiply_3x3(const float a[9], const float b[9], float out[9])
{
	for (uint32_t row = 0; row < 3; row++) {
		for (uint32_t col = 0; col < 3; col++) {
			out[row * 3 + col] = a[row * 3 + 0] * b[0 * 3 + col] +
			                     a[row * 3 + 1] * b[1 * 3 + col] +
			                     a[row * 3 + 2] * b[2 * 3 + col];
		}
	}
}

static void
matrix_transpose_vector_3x3(const float matrix[9], const float vector[3], float out[3])
{
	for (uint32_t row = 0; row < 3; row++) {
		out[row] = matrix[0 * 3 + row] * vector[0] + matrix[1 * 3 + row] * vector[1] +
		           matrix[2 * 3 + row] * vector[2];
	}
}

static void
matrix_vector_3x3(const float matrix[9], const float vector[3], float out[3])
{
	for (uint32_t row = 0; row < 3; row++) {
		out[row] = matrix[row * 3 + 0] * vector[0] + matrix[row * 3 + 1] * vector[1] +
		           matrix[row * 3 + 2] * vector[2];
	}
}

static bool
vector_normalize_3(float vector[3])
{
	const float length =
	    sqrtf(vector[0] * vector[0] + vector[1] * vector[1] + vector[2] * vector[2]);
	if (length < 1e-6f) {
		return false;
	}
	for (uint32_t axis = 0; axis < 3; axis++) {
		vector[axis] /= length;
	}
	return true;
}

static void
vector_cross_3(const float a[3], const float b[3], float out[3])
{
	out[0] = a[1] * b[2] - a[2] * b[1];
	out[1] = a[2] * b[0] - a[0] * b[2];
	out[2] = a[0] * b[1] - a[1] * b[0];
}

static void
psvr2_parse_camera_calibration(struct psvr2_hmd *hmd, const uint8_t *data, uint32_t size)
{
	static const size_t camera_config_offset = 0x18;

	const size_t transforms_offset =
	    camera_config_offset + 4 * sizeof(struct psvr2_camera_config_wire);
	const size_t required_size =
	    transforms_offset + 3 * sizeof(struct psvr2_camera_transform_wire);
	if (size < required_size || memcmp(data, "SIE", 3) != 0) {
		PSVR2_WARN(hmd, "VD camera calibration block has an unexpected layout");
		return;
	}

	const struct psvr2_camera_config_wire *cameras =
	    (const struct psvr2_camera_config_wire *)(data + camera_config_offset);
	const struct psvr2_camera_transform_wire *transforms =
	    (const struct psvr2_camera_transform_wire *)(data + transforms_offset);
	bool cameras_valid = true;
	for (uint32_t camera = 0; camera < 4; camera++) {
		cameras_valid &= cameras[camera].camera_id == camera && cameras[camera].width == 1016 &&
		                 cameras[camera].height == 1016;
	}
	if (!cameras_valid || transforms[0].from_camera != 0 || transforms[0].to_camera != 1 ||
	    transforms[1].from_camera != 2 || transforms[1].to_camera != 3 ||
	    transforms[2].from_camera != 2 || transforms[2].to_camera != 0) {
		PSVR2_WARN(hmd, "VD camera calibration identifiers or dimensions are unexpected");
		return;
	}

	for (uint32_t eye = 0; eye < 2; eye++) {
		hmd->camera_intrinsics[eye][0] = cameras[eye].intrinsics[0];
		hmd->camera_intrinsics[eye][1] = cameras[eye].intrinsics[4];
		hmd->camera_intrinsics[eye][2] = cameras[eye].intrinsics[2];
		hmd->camera_intrinsics[eye][3] = cameras[eye].intrinsics[5];
		memcpy(hmd->camera_distortion[eye], cameras[eye].distortion,
		       sizeof(hmd->camera_distortion[eye]));
	}

	float camera_0_to_1_rotation[9];
	float camera_0_in_1_translation[3];
	float camera_2_to_3_rotation[9];
	float camera_2_in_3_translation[3];
	float camera_2_to_0_rotation[9];
	float camera_2_in_0_translation[3];
	memcpy(camera_0_to_1_rotation, transforms[0].rotation, sizeof(camera_0_to_1_rotation));
	memcpy(camera_0_in_1_translation, transforms[0].translation, sizeof(camera_0_in_1_translation));
	memcpy(camera_2_to_3_rotation, transforms[1].rotation, sizeof(camera_2_to_3_rotation));
	memcpy(camera_2_in_3_translation, transforms[1].translation, sizeof(camera_2_in_3_translation));
	memcpy(camera_2_to_0_rotation, transforms[2].rotation, sizeof(camera_2_to_0_rotation));
	memcpy(camera_2_in_0_translation, transforms[2].translation, sizeof(camera_2_in_0_translation));

	/*
	 * The calibration stores transforms as point_to = R * point_from + t.
	 * Recover all four camera centres in camera 0 coordinates. Their two
	 * baselines define headset-right while the lower-to-upper midpoint defines
	 * headset-up. This captures the lower cameras' physical downward pitch,
	 * which the standalone SLAM_HIRAKI rotation does not.
	 */
	float neg_camera_0_in_1_translation[3] = {
	    -camera_0_in_1_translation[0],
	    -camera_0_in_1_translation[1],
	    -camera_0_in_1_translation[2],
	};
	float camera_1_in_camera_0[3];
	matrix_transpose_vector_3x3(camera_0_to_1_rotation, neg_camera_0_in_1_translation,
	                            camera_1_in_camera_0);

	float neg_camera_2_in_3_translation[3] = {
	    -camera_2_in_3_translation[0],
	    -camera_2_in_3_translation[1],
	    -camera_2_in_3_translation[2],
	};
	float camera_3_in_camera_2[3];
	float camera_3_offset_in_camera_0[3];
	float camera_3_in_camera_0[3];
	matrix_transpose_vector_3x3(camera_2_to_3_rotation, neg_camera_2_in_3_translation,
	                            camera_3_in_camera_2);
	matrix_vector_3x3(camera_2_to_0_rotation, camera_3_in_camera_2,
	                  camera_3_offset_in_camera_0);
	for (uint32_t axis = 0; axis < 3; axis++) {
		camera_3_in_camera_0[axis] =
		    camera_2_in_0_translation[axis] + camera_3_offset_in_camera_0[axis];
	}

	float headset_right[3];
	float headset_up_hint[3];
	for (uint32_t axis = 0; axis < 3; axis++) {
		const float bottom_midpoint = camera_1_in_camera_0[axis] * 0.5f;
		const float top_midpoint =
		    (camera_2_in_0_translation[axis] + camera_3_in_camera_0[axis]) * 0.5f;
		headset_right[axis] = camera_1_in_camera_0[axis];
		headset_up_hint[axis] = top_midpoint - bottom_midpoint;
	}
	float headset_forward[3];
	float headset_down[3];
	if (!vector_normalize_3(headset_right) || !vector_normalize_3(headset_up_hint)) {
		PSVR2_WARN(hmd, "VD camera calibration has a degenerate camera layout");
		return;
	}
	vector_cross_3(headset_up_hint, headset_right, headset_forward);
	if (!vector_normalize_3(headset_forward)) {
		PSVR2_WARN(hmd, "VD camera calibration has collinear camera baselines");
		return;
	}
	if (headset_forward[2] < 0.0f) {
		for (uint32_t axis = 0; axis < 3; axis++) {
			headset_forward[axis] = -headset_forward[axis];
		}
	}
	vector_cross_3(headset_forward, headset_right, headset_down);
	if (!vector_normalize_3(headset_down)) {
		PSVR2_WARN(hmd, "VD camera calibration could not produce an orthogonal basis");
		return;
	}

	for (uint32_t row = 0; row < 3; row++) {
		hmd->camera_head_to_camera[0][row * 3 + 0] = headset_right[row];
		hmd->camera_head_to_camera[0][row * 3 + 1] = headset_down[row];
		hmd->camera_head_to_camera[0][row * 3 + 2] = headset_forward[row];
	}
	matrix_multiply_3x3(camera_0_to_1_rotation, hmd->camera_head_to_camera[0],
	                   hmd->camera_head_to_camera[1]);

	float bottom_baseline_head[3];
	matrix_transpose_vector_3x3(hmd->camera_head_to_camera[0], camera_1_in_camera_0,
	                            bottom_baseline_head);
	for (uint32_t axis = 0; axis < 3; axis++) {
		hmd->camera_position[0][axis] = -0.5f * bottom_baseline_head[axis];
		hmd->camera_position[1][axis] = 0.5f * bottom_baseline_head[axis];
	}

	hmd->camera_calibration_valid = true;
	update_shared_camera_calibration(hmd);
	PSVR2_INFO(hmd,
	           "Loaded factory passthrough calibration: baseline %.2f mm, lower-camera pitch %.2f "
	           "degrees, camera fx %.2f/%.2f",
	           sqrtf(bottom_baseline_head[0] * bottom_baseline_head[0] +
	                 bottom_baseline_head[1] * bottom_baseline_head[1] +
	                 bottom_baseline_head[2] * bottom_baseline_head[2]) *
	               1000.0f,
	           atan2f(-headset_forward[1], headset_forward[2]) * 180.0f / (float)M_PI,
	           hmd->camera_intrinsics[0][0], hmd->camera_intrinsics[1][0]);
}

static void
psvr2_dump_vd_entry_once(struct psvr2_hmd *hmd, uint16_t type, const uint8_t *data, uint32_t size)
{
	static bool attempted[0x12] = {false};
	const char *dir = debug_get_option_psvr2_vd_capture_dir();
	if (dir == NULL || dir[0] == 0 || type >= ARRAY_SIZE(attempted) || attempted[type]) {
		return;
	}

	attempted[type] = true;
	char path[PATH_MAX];
	int path_len = snprintf(path, sizeof(path), "%s/psvr2-vd-entry-%02x.bin", dir, type);
	if (path_len < 0 || (size_t)path_len >= sizeof(path)) {
		PSVR2_WARN(hmd, "VD capture path is too long");
		return;
	}
	int fd = open(path, O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC, S_IRUSR | S_IWUSR);
	if (fd < 0) {
		PSVR2_WARN(hmd, "Could not create VD capture %s: %s", path, strerror(errno));
		return;
	}
	size_t written = 0;
	while (written < size) {
		ssize_t ret = write(fd, data + written, size - written);
		if (ret < 0 && errno == EINTR) {
			continue;
		}
		if (ret <= 0) {
			PSVR2_WARN(hmd, "Short write while saving VD capture %s", path);
			close(fd);
			unlink(path);
			return;
		}
		written += (size_t)ret;
	}
	if (close(fd) != 0) {
		PSVR2_WARN(hmd, "Could not close VD capture %s", path);
		return;
	}
	PSVR2_INFO(hmd, "Saved VD calibration entry 0x%02x (%u bytes) to %s", type, size, path);
}

/* A configured path opts in to persisting valid both-eye calibration.
 * Write privately to a temporary sibling and rename only after success. */
static void
psvr2_save_gaze_calibration(struct psvr2_hmd *hmd, const uint8_t *data, uint32_t size)
{
	const char *path = getenv("PSVR2_GAZE_CALIBRATION_PATH");
	if (path == NULL || path[0] == 0 || !psvr2_gaze_calibration_is_valid(data, size)) {
		return;
	}
	uint64_t hash = UINT64_C(14695981039346656037);
	for (uint32_t i = 0; i < size; i++) {
		hash = (hash ^ data[i]) * UINT64_C(1099511628211);
	}
	if (hmd->saved_gaze_calibration_size == size && hmd->saved_gaze_calibration_hash == hash &&
	    access(path, F_OK) == 0) {
		return;
	}
	char tmp_path[PATH_MAX];
	int length = snprintf(tmp_path, sizeof(tmp_path), "%s.tmp.XXXXXX", path);
	if (length < 0 || (size_t)length >= sizeof(tmp_path)) {
		PSVR2_WARN(hmd, "Gaze calibration path is too long");
		return;
	}
	int fd = mkstemp(tmp_path);
	if (fd < 0) {
		PSVR2_WARN(hmd, "Could not create gaze calibration temporary file");
		return;
	}
	bool ok = fcntl(fd, F_SETFD, FD_CLOEXEC) == 0 && fchmod(fd, S_IRUSR | S_IWUSR) == 0;
	size_t written = 0;
	while (ok && written < size) {
		ssize_t ret = write(fd, data + written, size - written);
		if (ret < 0 && errno == EINTR) {
			continue;
		}
		if (ret <= 0) {
			ok = false;
			break;
		}
		written += (size_t)ret;
	}
	if (close(fd) != 0) {
		ok = false;
	}
	if (!ok || rename(tmp_path, path) != 0) {
		unlink(tmp_path);
		PSVR2_WARN(hmd, "Could not save gaze calibration to '%s'", path);
		return;
	}
	hmd->saved_gaze_calibration_hash = hash;
	hmd->saved_gaze_calibration_size = size;
	PSVR2_INFO(hmd, "Saved gaze calibration to '%s'", path);
}

static void LIBUSB_CALL
vd_xfer_cb(struct libusb_transfer *xfer)
{
	DRV_TRACE_MARKER();

	if (!psvr2_usb_xfer_continue(xfer, "VD")) {
		return;
	}

	struct psvr2_hmd *hmd = xfer->user_data;
	uint8_t *cursor = xfer->buffer;
	uint32_t remaining = (uint32_t)xfer->actual_length;

	while (remaining >= sizeof(struct psvr2_vd_header)) {
		struct psvr2_vd_header *header = (struct psvr2_vd_header *)cursor;
		uint32_t length = __le32_to_cpu(header->length);
		uint16_t entry_count = __le16_to_cpu(header->entry_count);
		if (cursor[0] != 'V' || cursor[1] != 'D' || length > remaining ||
		    length < sizeof(struct psvr2_vd_header) + entry_count * sizeof(struct psvr2_vd_entry)) {
			break;
		}

		struct psvr2_vd_entry *entries = (struct psvr2_vd_entry *)(cursor + sizeof(*header));
		for (uint16_t i = 0; i < entry_count; i++) {
			uint16_t type = __le16_to_cpu(entries[i].type);
			uint32_t size = __le32_to_cpu(entries[i].size);
			uint32_t offset = __le32_to_cpu(entries[i].offset);
			if (offset > length || size > length - offset) {
				continue;
			}
			if (type == 0x03) {
				psvr2_save_gaze_calibration(hmd, cursor + offset, size);
			}
			if (type == 0x11) {
				psvr2_parse_camera_calibration(hmd, cursor + offset, size);
				if (hmd->lighthouse_sync != NULL &&
				    !psvr2_lighthouse_sync_set_calibration(hmd->lighthouse_sync, cursor + offset, size)) {
					PSVR2_WARN(hmd, "Unknown camera calibration, can't align lighthouse devices");
				}
			}
			if (type == 0x0a || type == 0x0b || type == 0x11) {
				psvr2_dump_vd_entry_once(hmd, type, cursor + offset, size);
			}
		}

		cursor += length;
		remaining -= length;
	}

	os_mutex_lock(&hmd->data_lock);
	psvr2_usb_resubmit(xfer);
	os_mutex_unlock(&hmd->data_lock);
}

static void *
psvr2_usb_thread(void *ptr)
{
	U_TRACE_SET_THREAD_NAME("PSVR2: USB communication");

	struct psvr2_hmd *hmd = ptr;

	os_thread_helper_lock(&hmd->usb_thread);
	while (os_thread_helper_is_running_locked(&hmd->usb_thread) && !hmd->usb_complete) {
		os_thread_helper_unlock(&hmd->usb_thread);

		/* Bound shutdown latency without relying on a newer libusb wake API. */
		struct timeval timeout = {.tv_sec = 0, .tv_usec = 100000};
		libusb_handle_events_timeout_completed(hmd->ctx, &timeout, &hmd->usb_complete);

		os_thread_helper_lock(&hmd->usb_thread);
	}

	os_thread_helper_unlock(&hmd->usb_thread);

	// Shut down USB communication
	psvr2_usb_stop(hmd);

	/* Cancellation is asynchronous. Do not free transfers or callback state
	 * until libusb has delivered a terminal callback for every active one. */
	for (;;) {
		os_thread_helper_lock(&hmd->usb_thread);
		int active = hmd->usb_active_xfers;
		os_thread_helper_unlock(&hmd->usb_thread);
		if (active == 0) {
			break;
		}
		int ret = libusb_handle_events(hmd->ctx);
		if (ret < 0 && ret != LIBUSB_ERROR_INTERRUPTED) {
			PSVR2_ERROR(hmd, "USB event drain failed: %d", ret);
			os_nanosleep(U_TIME_1S_IN_NS / 100);
		}
	}

	return NULL;
}

struct psvr2_interface_info
{
	int interface_no;
	int altmode;
	const char *name;
};

struct psvr2_interface_info interface_list[] = {
    {.interface_no = PSVR2_STATUS_INTERFACE, .altmode = 1, .name = "status"},
    {.interface_no = PSVR2_SLAM_INTERFACE, .altmode = 0, .name = "SLAM"},
    {.interface_no = PSVR2_GAZE_INTERFACE, .altmode = 0, .name = "Gaze"},
    {.interface_no = PSVR2_CAMERA_INTERFACE, .altmode = 0, .name = "Camera"},
    {.interface_no = PSVR2_LD_INTERFACE, .altmode = 0, .name = "LED Detector"},
    {.interface_no = PSVR2_RP_INTERFACE, .altmode = 0, .name = "Relocalizer"},
    {.interface_no = PSVR2_VD_INTERFACE, .altmode = 0, .name = "VD"},
};

static bool
psvr2_usb_open(struct psvr2_hmd *hmd, struct xrt_prober_device *xpdev)
{
	int res;

	res = libusb_init(&hmd->ctx);
	if (res < 0) {
		PSVR2_ERROR(hmd, "Failed to init USB");
		return false;
	}

	hmd->dev = libusb_open_device_with_vid_pid(hmd->ctx, xpdev->vendor_id, xpdev->product_id);
	if (hmd->dev == NULL) {
		PSVR2_ERROR(hmd, "Failed to open USB device");
		return false;
	}

	for (size_t i = 0; i < sizeof(interface_list) / sizeof(interface_list[0]); i++) {
		int intf_no = interface_list[i].interface_no;
		int altmode = interface_list[i].altmode;
		const char *name = interface_list[i].name;

		res = libusb_claim_interface(hmd->dev, intf_no);
		if (res < 0) {
			PSVR2_ERROR(hmd, "Failed to claim USB %s interface", name);
			return false;
		}
		res = libusb_set_interface_alt_setting(hmd->dev, intf_no, altmode);
		if (res < 0) {
			PSVR2_ERROR(hmd, "Failed to set USB %s interface alt %d", name, altmode);
			return false;
		}
	}

	return true;
}

bool
get_psvr2_control(struct psvr2_hmd *hmd, uint16_t report_id, uint8_t subcmd, uint8_t *out_data, uint32_t buf_size)
{
	struct sie_ctrl_pkt pkt = {0};
	int ret;

	assert(buf_size <= sizeof(pkt.data));

	pkt.report_id = __cpu_to_le16(report_id);
	pkt.subcmd = __cpu_to_le16(subcmd);
	pkt.len = __cpu_to_le32(buf_size);

	ret = libusb_control_transfer(hmd->dev, LIBUSB_REQUEST_TYPE_VENDOR | LIBUSB_RECIPIENT_ENDPOINT | 0x80, 0x1,
	                              report_id, 0x0, (unsigned char *)&pkt, buf_size + 8, 100);
	if (ret < 0) {
		PSVR2_ERROR(hmd, "Failed to get report id %u subcmd %u, reason %d", report_id, subcmd, ret);
		return false;
	}

	memcpy(out_data, pkt.data, buf_size);

	return true;
}

bool
send_psvr2_control(struct psvr2_hmd *hmd, uint16_t report_id, uint8_t subcmd, uint8_t *pkt_data, uint32_t pkt_len)
{
	struct sie_ctrl_pkt pkt;
	int ret;

	assert(pkt_len <= sizeof(pkt.data));

	pkt.report_id = __cpu_to_le16(report_id);
	pkt.subcmd = __cpu_to_le16(subcmd);
	pkt.len = __cpu_to_le32(pkt_len);
	if (pkt_len > 0) {
		if (pkt_data == NULL) {
			return false;
		}
		memcpy(pkt.data, pkt_data, pkt_len);
	}

	ret = libusb_control_transfer(hmd->dev, LIBUSB_REQUEST_TYPE_VENDOR | LIBUSB_RECIPIENT_ENDPOINT, 0x9, report_id,
	                              0x0, (unsigned char *)&pkt, pkt_len + 8, 100);
	if (ret < 0) {
		PSVR2_ERROR(hmd, "Failed to send report id %u subcmd %u", report_id, subcmd);
		return false;
	}

	return true;
}

bool
set_camera_mode(struct psvr2_hmd *hmd, enum psvr2_camera_mode mode)
{
	struct camera_cmd
	{
		__le32 data[2];
	} cmd;

	cmd.data[0] = __cpu_to_le32(0x1);
	cmd.data[1] = __cpu_to_le32(mode);

	PSVR2_DEBUG(hmd, "Setting camera mode to 0x%x", mode);

	return send_psvr2_control(hmd, PSVR2_REPORT_ID_SET_CAMERA_MODE, 0x1, (uint8_t *)(&cmd), sizeof(cmd));
}

/*!
 * Sets the exposure of the LED detector, with the gain Sony's driver uses. The rest of the report is byte for byte what
 * Sony's driver sends.
 */
static void
set_led_detector_exposure(struct psvr2_hmd *hmd, uint32_t exposure_us)
{
	const uint8_t data[] = {
	    0x55, 0x00, 0x00, 0x00, exposure_us & 0xff, (exposure_us >> 8) & 0xff, 0x00, 0x00, //
	    0x01, 0x00, 0x80, 0x24, 0x00,               0x00,                      0x00, 0x00,
	};
	struct sie_ctrl_pkt pkt = {0};
	pkt.report_id = __cpu_to_le16(PSVR2_REPORT_ID_SET_LD_GAIN_EXPOSURE);
	pkt.subcmd = __cpu_to_le16(1);
	pkt.len = __cpu_to_le32(sizeof(data));
	memcpy(pkt.data, data, sizeof(data));

	// Sony's driver has a wValue of zero here instead of the report ID.
	int ret = libusb_control_transfer(hmd->dev, LIBUSB_REQUEST_TYPE_VENDOR | LIBUSB_RECIPIENT_ENDPOINT, 0x9, 0x0, 0x0,
	                                  (unsigned char *)&pkt, (uint16_t)(sizeof(data) + 8), 100);
	if (ret < 0) {
		PSVR2_WARN(hmd, "Failed to set the LED detector's exposure: %s", libusb_error_name(ret));
	}
}

static void
toggle_camera_enable(struct psvr2_hmd *hmd)
{
	hmd->camera_enable = !hmd->camera_enable;

	struct u_var_button *btn = &hmd->camera_enable_btn;
	snprintf(btn->label, sizeof(btn->label),
	         hmd->camera_enable ? "Disable camera streams" : "Enable camera streams");

	if (hmd->camera_enable) {
		set_camera_mode(hmd, hmd->camera_mode);
	} else {
		set_camera_mode(hmd, PSVR2_CAMERA_MODE_OFF);
	}
}

bool
set_brightness(struct psvr2_hmd *hmd, float brightness)
{
	if (!isfinite(brightness)) {
		return false;
	}
	uint8_t brightness_byte = (uint8_t)(CLAMP(brightness, 0.0f, 1.0f) * 31.0f);

	return send_psvr2_control(hmd, PSVR2_REPORT_ID_SET_BRIGHTNESS, 1, &brightness_byte, sizeof(brightness_byte));
}

bool
get_firmware_info(struct psvr2_hmd *hmd, struct pkt_firmware_info *out_firmware_info)
{
	if (!get_psvr2_control(hmd, 0x81, 0x1, (uint8_t *)out_firmware_info, sizeof(*out_firmware_info))) {
		PSVR2_ERROR(hmd, "Failed to get device firmware info packet.");
		return false;
	}

	return true;
}

static xrt_result_t
psvr2_get_brightness(struct xrt_device *xdev, float *brightness)
{
	struct psvr2_hmd *hmd = psvr2_hmd(xdev);

	os_mutex_lock(&hmd->data_lock);
	*brightness = hmd->brightness;
	os_mutex_unlock(&hmd->data_lock);

	return XRT_SUCCESS;
}

static xrt_result_t
psvr2_set_brightness(struct xrt_device *xdev, float brightness, bool relative)
{
	struct psvr2_hmd *hmd = psvr2_hmd(xdev);

	if (!isfinite(brightness)) {
		return XRT_ERROR_OUTPUT_REQUEST_FAILURE;
	}
	if (relative) {
		os_mutex_lock(&hmd->data_lock);
		brightness += hmd->brightness;
		os_mutex_unlock(&hmd->data_lock);
	}
	brightness = CLAMP(brightness, 0.0f, 1.0f);

	if (!set_brightness(hmd, brightness)) {
		PSVR2_ERROR(hmd, "Failed to set brightness to %.2f", brightness);
		return XRT_ERROR_OUTPUT_REQUEST_FAILURE;
	}

	os_mutex_lock(&hmd->data_lock);
	hmd->brightness = brightness;
	os_mutex_unlock(&hmd->data_lock);

	return XRT_SUCCESS;
}

/* The Toolkit dispatcher uses report 0x08/subcommand 1 and one byte for
 * HMD rumble. The physical intensity scale is not yet hardware-verified. */
static void *
psvr2_haptic_thread(void *ptr)
{
	struct psvr2_hmd *hmd = ptr;
	uint64_t sent_generation = 0;
	bool motor_may_be_running = false;
	os_thread_helper_lock(&hmd->haptic_thread);
	while (os_thread_helper_is_running_locked(&hmd->haptic_thread)) {
		int64_t now = os_monotonic_get_ns();
		if (hmd->haptic_level != 0 && now >= hmd->haptic_deadline_ns) {
			hmd->haptic_level = 0;
			hmd->haptic_generation++;
		}
		uint8_t level = hmd->haptic_level;
		uint64_t generation = hmd->haptic_generation;
		os_thread_helper_unlock(&hmd->haptic_thread);
		if (generation != sent_generation) {
			/* A timed-out start may still have reached the device. */
			if (level != 0) {
				motor_may_be_running = true;
			}
			if (send_psvr2_control(hmd, PSVR2_REPORT_ID_SET_PERIPHERAL,
			                       PSVR2_SET_PERIPHERAL_SUBCMD_MOTOR, &level, 1)) {
				motor_may_be_running = level != 0;
				sent_generation = generation;
			} else {
				PSVR2_WARN(hmd, "Experimental HMD vibration command failed");
			}
		}
		os_nanosleep(U_TIME_1MS_IN_NS * 10);
		os_thread_helper_lock(&hmd->haptic_thread);
	}
	os_thread_helper_unlock(&hmd->haptic_thread);
	if (motor_may_be_running) {
		uint8_t stop = 0;
		(void)send_psvr2_control(hmd, PSVR2_REPORT_ID_SET_PERIPHERAL,
		                         PSVR2_SET_PERIPHERAL_SUBCMD_MOTOR, &stop, 1);
	}
	return NULL;
}

static xrt_result_t
psvr2_hmd_set_output(struct xrt_device *xdev, enum xrt_output_name name, const struct xrt_output_value *value)
{
	struct psvr2_hmd *hmd = psvr2_hmd(xdev);
	if (name != XRT_OUTPUT_NAME_PSVR2_HAPTIC || !hmd->haptic_thread.initialized ||
	    value == NULL || value->type != XRT_OUTPUT_VALUE_TYPE_VIBRATION) {
		return XRT_ERROR_OUTPUT_UNSUPPORTED;
	}
	const struct xrt_output_value_vibration vibration = value->vibration;
	if (!isfinite(vibration.amplitude)) {
		return XRT_ERROR_OUTPUT_REQUEST_FAILURE;
	}
	float amplitude = CLAMP(vibration.amplitude, 0.0f, 1.0f);
	int64_t duration = vibration.duration_ns;
	if (duration == XRT_MIN_HAPTIC_DURATION) {
		/* Allow several worker ticks for the shortest requested pulse. */
		duration = U_TIME_1MS_IN_NS * 50;
	}
	uint8_t level = duration > 0 ? (uint8_t)(amplitude * 255.0f) : 0;
	int64_t now = os_monotonic_get_ns();
	int64_t deadline = now;
	if (level != 0) {
		deadline = duration > INT64_MAX - now ? INT64_MAX : now + duration;
	}
	os_thread_helper_lock(&hmd->haptic_thread);
	hmd->haptic_level = level;
	hmd->haptic_deadline_ns = deadline;
	hmd->haptic_generation++;
	os_thread_helper_unlock(&hmd->haptic_thread);
	return XRT_SUCCESS;
}

static xrt_result_t
psvr2_hmd_get_compositor_info(struct xrt_device *xdev,
                              const struct xrt_device_compositor_mode *mode,
                              struct xrt_device_compositor_info *out_info)
{
	// @note The scanout duration is the same for both 90hz and 120hz VR modes
	const double scanout_duration = 2040.0 / 2200.0;

	*out_info = (struct xrt_device_compositor_info){
	    .scanout_direction = XRT_SCANOUT_DIRECTION_TOP_TO_BOTTOM,
	    .scanout_time_ns = mode->frame_interval_ns * scanout_duration,
	};

	return XRT_SUCCESS;
}

static void
cycle_camera_mode(struct psvr2_hmd *hmd)
{
	struct u_var_button *btn = &hmd->camera_mode_btn;

	switch (hmd->camera_mode) {
	default:
		hmd->camera_mode++;
		snprintf(btn->label, sizeof(btn->label), "Camera Mode 0x%x", hmd->camera_mode);
		break;
	case PSVR2_CAMERA_MODE_BOTTOM_SBS_BC4:
		hmd->camera_mode = PSVR2_CAMERA_MODE_BOTTOM_SBS_CROPPED;
		snprintf(btn->label, sizeof(btn->label), "Camera Mode 0x1");
		break;
	}

	if (hmd->camera_enable) {
		set_camera_mode(hmd, hmd->camera_mode);
	} else {
		set_camera_mode(hmd, PSVR2_CAMERA_MODE_OFF);
	}
}


static bool
psvr2_usb_start(struct psvr2_hmd *hmd)
{
	bool result = false;
	int res;

	/* Status endpoint */
	hmd->status_xfer = libusb_alloc_transfer(0);
	if (hmd->status_xfer == NULL) {
		PSVR2_ERROR(hmd, "Could not alloc USB transfer for status reports");
		goto out;
	}
	uint8_t *status_buf = malloc(USB_STATUS_XFER_SIZE);
	if (status_buf == NULL) {
		PSVR2_ERROR(hmd, "Could not allocate USB transfer buffer");
		goto out;
	}
	libusb_fill_interrupt_transfer(hmd->status_xfer, hmd->dev, LIBUSB_ENDPOINT_IN | PSVR2_STATUS_ENDPOINT,
	                               status_buf, USB_STATUS_XFER_SIZE, status_xfer_cb, hmd, 0);
	hmd->status_xfer->flags |= LIBUSB_TRANSFER_FREE_BUFFER;

	res = psvr2_usb_submit(hmd, hmd->status_xfer);
	if (res < 0) {
		PSVR2_ERROR(hmd, "Could not submit USB transfer for status reports");
		goto out;
	}

	/* Camera data */
	hmd->camera_enable = true;
	long camera_mode = debug_get_num_option_psvr2_camera_mode();
	if (camera_mode < PSVR2_CAMERA_MODE_OFF || camera_mode > PSVR2_CAMERA_MODE_BOTTOM_SBS_BC4) {
		PSVR2_WARN(hmd, "Invalid PSVR2_CAMERA_MODE %ld, using mode 0x%x", camera_mode,
		           PSVR2_CAMERA_MODE_BOTTOM_SBS_BC4);
		camera_mode = PSVR2_CAMERA_MODE_BOTTOM_SBS_BC4;
	}
	hmd->camera_mode = (enum psvr2_camera_mode)camera_mode;
	const long ld_exposure_us = debug_get_num_option_psvr2_lighthouse_sync_exposure_us();
	if (hmd->lighthouse_sync != NULL && ld_exposure_us > 0) {
		// Longer ones would have the base stations' flashes stay for as long as lamps do.
		set_led_detector_exposure(hmd, (uint32_t)CLAMP(ld_exposure_us, 100, 2000));
	}
	if (!set_camera_mode(hmd, hmd->camera_mode)) {
		PSVR2_ERROR(hmd, "Could not set camera mode");
		goto out;
	}

	/* The original driver's receive buffer is 0x200100 bytes. Larger
	 * transfers are opt-in until device behaviour is validated. */
	const size_t camera_transfer_size = debug_get_bool_option_psvr2_vi_large_transfers()
	                                        ? 0x200100u : USB_CAM_MODE10_XFER_SIZE;
	for (int i = 0; i < NUM_CAM_XFERS; i++) {
		hmd->camera_xfers[i] = libusb_alloc_transfer(0);
		if (hmd->camera_xfers[i] == NULL) {
			PSVR2_ERROR(hmd, "Could not alloc USB transfer %d for camera data", i);
			goto out;
		}

		uint8_t *recv_buf = malloc(camera_transfer_size);
		if (recv_buf == NULL) {
			PSVR2_ERROR(hmd, "Could not allocate USB transfer buffer");
			goto out;
		}

		libusb_fill_bulk_transfer(hmd->camera_xfers[i], hmd->dev, LIBUSB_ENDPOINT_IN | PSVR2_CAMERA_ENDPOINT,
		                          recv_buf, (int)camera_transfer_size, img_xfer_cb, hmd, 0);
		hmd->camera_xfers[i]->flags |= LIBUSB_TRANSFER_FREE_BUFFER;

		res = psvr2_usb_submit(hmd, hmd->camera_xfers[i]);
		if (res < 0) {
			PSVR2_ERROR(hmd, "Could not submit USB transfer %d for camera data", i);
			goto out;
		}
	}

	/* SLAM endpoint */
	hmd->slam_xfer = libusb_alloc_transfer(0);
	if (hmd->slam_xfer == NULL) {
		PSVR2_ERROR(hmd, "Could not alloc USB transfer for SLAM data");
		goto out;
	}
	uint8_t *slam_buf = malloc(USB_SLAM_XFER_SIZE);
	if (slam_buf == NULL) {
		PSVR2_ERROR(hmd, "Could not allocate USB transfer buffer");
		goto out;
	}
	libusb_fill_bulk_transfer(hmd->slam_xfer, hmd->dev, LIBUSB_ENDPOINT_IN | PSVR2_SLAM_ENDPOINT, slam_buf,
	                          USB_SLAM_XFER_SIZE, slam_xfer_cb, hmd, 0);
	hmd->slam_xfer->flags |= LIBUSB_TRANSFER_FREE_BUFFER;

	res = psvr2_usb_submit(hmd, hmd->slam_xfer);
	if (res < 0) {
		PSVR2_ERROR(hmd, "Could not submit USB transfer for SLAM data");
		goto out;
	}

	/* LD endpoint */
	hmd->led_detector_xfer = libusb_alloc_transfer(0);
	if (hmd->led_detector_xfer == NULL) {
		PSVR2_ERROR(hmd, "Could not alloc USB transfer for LED Detector data");
		goto out;
	}
	uint8_t *led_detector_buf = malloc(USB_LD_XFER_SIZE);
	if (led_detector_buf == NULL) {
		PSVR2_ERROR(hmd, "Could not allocate USB transfer buffer");
		goto out;
	}
	libusb_fill_bulk_transfer(hmd->led_detector_xfer, hmd->dev, LIBUSB_ENDPOINT_IN | PSVR2_LD_ENDPOINT,
	                          led_detector_buf, USB_LD_XFER_SIZE, ld_xfer_cb, hmd, 0);
	hmd->led_detector_xfer->flags |= LIBUSB_TRANSFER_FREE_BUFFER;

	res = psvr2_usb_submit(hmd, hmd->led_detector_xfer);
	if (res < 0) {
		PSVR2_ERROR(hmd, "Could not submit USB transfer for LED Detector data");
		goto out;
	}

	/* RP endpoint */
	hmd->relocalizer_xfer = libusb_alloc_transfer(0);
	if (hmd->relocalizer_xfer == NULL) {
		PSVR2_ERROR(hmd, "Could not alloc USB transfer for RP data");
		goto out;
	}
	uint8_t *relocalizer_buf = malloc(USB_RP_XFER_SIZE);
	if (relocalizer_buf == NULL) {
		PSVR2_ERROR(hmd, "Could not allocate USB transfer buffer");
		goto out;
	}
	libusb_fill_bulk_transfer(hmd->relocalizer_xfer, hmd->dev, LIBUSB_ENDPOINT_IN | PSVR2_RP_ENDPOINT,
	                          relocalizer_buf, USB_RP_XFER_SIZE, dump_xfer_cb, hmd, 0);
	hmd->relocalizer_xfer->flags |= LIBUSB_TRANSFER_FREE_BUFFER;

	res = psvr2_usb_submit(hmd, hmd->relocalizer_xfer);
	if (res < 0) {
		PSVR2_ERROR(hmd, "Could not submit USB transfer for RP data");
		goto out;
	}

	/* VD endpoint */
	hmd->vd_xfer = libusb_alloc_transfer(0);
	if (hmd->vd_xfer == NULL) {
		PSVR2_ERROR(hmd, "Could not alloc USB transfer for VD data");
		goto out;
	}
	/* The original driver requests up to 0x40000 bytes from endpoint 0x8b.
	 * Keep the established size unless the diagnostic is enabled. */
	const int vd_transfer_size = debug_get_bool_option_psvr2_vd_large_transfers()
	                                 ? 0x40000 : USB_VD_XFER_SIZE;
	uint8_t *vd_buf = malloc((size_t)vd_transfer_size);
	if (vd_buf == NULL) {
		PSVR2_ERROR(hmd, "Could not allocate USB transfer buffer");
		goto out;
	}
	libusb_fill_bulk_transfer(hmd->vd_xfer, hmd->dev, LIBUSB_ENDPOINT_IN | PSVR2_VD_ENDPOINT, vd_buf,
	                          vd_transfer_size, vd_xfer_cb, hmd, 0);
	hmd->vd_xfer->flags |= LIBUSB_TRANSFER_FREE_BUFFER;

	res = psvr2_usb_submit(hmd, hmd->vd_xfer);
	if (res < 0) {
		PSVR2_ERROR(hmd, "Could not submit USB transfer for VD data");
		goto out;
	}

	res = psvr2_start_gaze_tracking(hmd);
	if (res != 0) {
		PSVR2_ERROR(hmd, "Could not start gaze tracking");
		goto out;
	}

	result = true;

out:
	return result;
}

static void
set_slam_correction(struct psvr2_hmd *hmd)
{
	os_mutex_lock(&hmd->data_lock);
	math_pose_invert(&hmd->last_slam_pose, &hmd->slam_correction_pose);
	U_ZERO(&hmd->slam_align);
	hmd->have_gravity_correction = false;
	hmd->slam_aligned_vts_ns = hmd->last_slam_vts_ns;
	os_mutex_unlock(&hmd->data_lock);
}

static void
reset_slam_correction(struct psvr2_hmd *hmd)
{
	os_mutex_lock(&hmd->data_lock);
	hmd->slam_correction_pose = (struct xrt_pose)SLAM_POSE_CORRECTION;
	U_ZERO(&hmd->slam_align);
	hmd->have_gravity_correction = false;
	hmd->slam_aligned_vts_ns = hmd->last_slam_vts_ns;
	os_mutex_unlock(&hmd->data_lock);
}

static void
update_brightness(struct psvr2_hmd *hmd)
{
	(void)set_brightness(hmd, hmd->brightness);
}

#define TRANSFERS_LIST(_, hmd)                                                                                         \
	for (int i = 0; i < NUM_CAM_XFERS; i++) {                                                                      \
		_(hmd->camera_xfers[i])                                                                                \
	}                                                                                                              \
	_(hmd->status_xfer)                                                                                            \
	_(hmd->slam_xfer)                                                                                              \
	_(hmd->led_detector_xfer)                                                                                      \
	_(hmd->relocalizer_xfer)                                                                                       \
	_(hmd->vd_xfer)                                                                                                \
	_(hmd->gaze_xfer)

static void
psvr2_usb_stop(struct psvr2_hmd *hmd)
{
#define X(xfer)                                                                                                        \
	if (xfer) {                                                                                                    \
		if (libusb_cancel_transfer(xfer) != 0) {                                                               \
			PSVR2_ERROR(hmd, "failed to cancel transfer");                                                 \
		}                                                                                                      \
	}

	os_mutex_lock(&hmd->data_lock);
	TRANSFERS_LIST(X, hmd);
	os_mutex_unlock(&hmd->data_lock);

#undef X
}

void
psvr2_usb_destroy(struct psvr2_hmd *hmd)
{
#define X(xfer)                                                                                                        \
	if (xfer) {                                                                                                    \
		libusb_free_transfer(xfer);                                                                            \
		xfer = NULL;                                                                                           \
	}

	TRANSFERS_LIST(X, hmd);

#undef X
}

struct distortion_calibration_block
{
	uint8_t version_unk;
	uint8_t unk[7];
	float distortion_params[32];
};

static void
psvr2_setup_distortion_and_fovs(struct psvr2_hmd *hmd)
{
	/* Each eye has an X offset, a Y offset, and two scale
	 * factors (the main scale factor, and another that
	 * allows for tilting the view, set to 0 for no tilt).
	 * It seems to be stored like this:
	 * struct calibration_t {
	 *	float offsetx_left;
	 *	float offsety_left;
	 *	float offsetx_right;
	 *	float offsety_right;
	 *	float scale1_left;
	 *	float scale2_left;
	 *	float scale1_right;
	 *	float scale2_right;
	 * } calibration;
	 * */
	struct distortion_calibration_block calibration_block;

	uint8_t buf[0x100];
	get_psvr2_control(hmd, 0x8f, 1, buf, sizeof buf);
	memcpy(&calibration_block, buf, sizeof calibration_block);

	memset(hmd->distortion_calibration, 0, sizeof(hmd->distortion_calibration));
	if (calibration_block.version_unk < 4) {
		hmd->distortion_calibration[0] = -0.09919293;
		hmd->distortion_calibration[2] = 0.09919293;
	} else {
		float *p = calibration_block.distortion_params;

		hmd->distortion_calibration[0] = (((-p[0] - p[6]) * 29.9 + 14.95) / 1000.0 - 3.22) / 32.46199;
		hmd->distortion_calibration[1] = (((-p[1] * 29.9) + 14.95) / 1000.0) / 32.46199;

		hmd->distortion_calibration[2] = (((p[6] - p[2]) * 29.9 + 14.95) / 1000.0 + 3.22) / 32.46199;
		hmd->distortion_calibration[3] = (((-p[3] * 29.9) + 14.95) / 1000.0) / 32.46199;

		float left = -p[4] * M_PI / 180.0;
		hmd->distortion_calibration[4] = cosf(left);
		hmd->distortion_calibration[5] = sinf(left);

		float right = -p[5] * M_PI / 180.0;
		hmd->distortion_calibration[6] = cosf(right);
		hmd->distortion_calibration[7] = sinf(right);
	}

	struct xrt_fov *fovs = hmd->base.hmd->distortion.fov;
	fovs[0].angle_up = 53.0f * (M_PI / 180.0f);
	fovs[0].angle_down = -53.0f * (M_PI / 180.0f);
	fovs[0].angle_left = -61.5f * (M_PI / 180.0f);
	fovs[0].angle_right = 43.5f * (M_PI / 180.0f);

	fovs[1].angle_up = fovs[0].angle_up;
	fovs[1].angle_down = fovs[0].angle_down;
	fovs[1].angle_left = -fovs[0].angle_right;
	fovs[1].angle_right = -fovs[0].angle_left;
}

static xrt_result_t
psvr2_begin_feature(struct xrt_device *xdev, enum xrt_device_feature_type type)
{
	struct psvr2_hmd *hmd = psvr2_hmd(xdev);

	os_mutex_lock(&hmd->et_data.data_mutex);
	switch (type) {
	case XRT_DEVICE_FEATURE_EYE_TRACKING: hmd->eye_feature_enabled = true; break;
	case XRT_DEVICE_FEATURE_FACE_TRACKING: hmd->face_feature_enabled = true; break;
	default:
		os_mutex_unlock(&hmd->et_data.data_mutex);
		return XRT_ERROR_FEATURE_NOT_SUPPORTED;
	}

	if (hmd->eye_feature_enabled || hmd->face_feature_enabled) {
		hmd->et_data.want_enabled = true;
	}

	os_mutex_unlock(&hmd->et_data.data_mutex);
	return XRT_SUCCESS;
}

static xrt_result_t
psvr2_end_feature(struct xrt_device *xdev, enum xrt_device_feature_type type)
{
	struct psvr2_hmd *hmd = psvr2_hmd(xdev);

	os_mutex_lock(&hmd->et_data.data_mutex);
	switch (type) {
	case XRT_DEVICE_FEATURE_EYE_TRACKING: hmd->eye_feature_enabled = false; break;
	case XRT_DEVICE_FEATURE_FACE_TRACKING: hmd->face_feature_enabled = false; break;
	default:
		os_mutex_unlock(&hmd->et_data.data_mutex);
		return XRT_ERROR_FEATURE_NOT_SUPPORTED;
	}

	if (!hmd->eye_feature_enabled && !hmd->face_feature_enabled) {
		hmd->et_data.want_enabled = false;
	}

	os_mutex_unlock(&hmd->et_data.data_mutex);
	return XRT_SUCCESS;
}

static struct xrt_binding_input_pair vive_pro_inputs_psvr2[] = {
    {XRT_INPUT_VIVEPRO_SYSTEM_CLICK, XRT_INPUT_PSVR2_SYSTEM_CLICK},
};

static struct xrt_binding_input_pair blubur_s1_inputs_psvr2[] = {
    {XRT_INPUT_BLUBUR_S1_MENU_CLICK, XRT_INPUT_PSVR2_SYSTEM_CLICK},
};

static struct xrt_binding_input_pair eye_gaze_inputs_psvr2[] = {
    {XRT_INPUT_GENERIC_EYE_GAZE_POSE, XRT_INPUT_GENERIC_EYE_GAZE_POSE},
};

static struct xrt_binding_profile psvr2_binding_profiles[] = {
    {
        .name = XRT_DEVICE_EYE_GAZE_INTERACTION,
        .inputs = eye_gaze_inputs_psvr2,
        .input_count = ARRAY_SIZE(eye_gaze_inputs_psvr2),
    },
    {
        .name = XRT_DEVICE_VIVE_PRO,
        .inputs = vive_pro_inputs_psvr2,
        .input_count = ARRAY_SIZE(vive_pro_inputs_psvr2),
    },
    {
        .name = XRT_DEVICE_BLUBUR_S1,
        .inputs = blubur_s1_inputs_psvr2,
        .input_count = ARRAY_SIZE(blubur_s1_inputs_psvr2),
    },
};

//! Like mkdir -p, for an absolute path.
static bool
make_dirs(char *path)
{
	for (char *slash = strchr(path + 1, '/'); slash != NULL; slash = strchr(slash + 1, '/')) {
		*slash = '\0';
		const bool ok = mkdir(path, 0755) == 0 || errno == EEXIST;
		*slash = '/';
		if (!ok) {
			return false;
		}
	}
	return mkdir(path, 0755) == 0 || errno == EEXIST;
}

static void
create_lighthouse_sync(struct psvr2_hmd *hmd)
{
	char dir[PATH_MAX];
	if (u_file_get_path_in_config_dir("psvr2/lighthouse_sync", dir, sizeof(dir)) <= 0 ||
	    !make_dirs(dir)) {
		PSVR2_WARN(hmd, "No directory to keep the lighthouse alignment in");
		return;
	}

	struct psvr2_lighthouse_sync_params params = {
	    .log_level = MIN(hmd->log_level, U_LOGGING_INFO),
	    .state_dir = dir,
	    .record_dir = debug_get_option_psvr2_lighthouse_sync_record(),
	    .exposure_us = CLAMP(debug_get_num_option_psvr2_lighthouse_sync_exposure_us(), 0, 2000),
	};
	hmd->lighthouse_sync = psvr2_lighthouse_sync_create(&params);
}

struct psvr2_lighthouse_sync *
psvr2_hmd_get_lighthouse_sync(struct xrt_device *xdev)
{
	return psvr2_hmd(xdev)->lighthouse_sync;
}

struct xrt_device *
psvr2_hmd_create(struct xrt_prober_device *xpdev)
{
	DRV_TRACE_MARKER();

	// This indicates you won't be using Monado's built-in tracking algorithms.
	enum u_device_alloc_flags flags =
	    (enum u_device_alloc_flags)(U_DEVICE_ALLOC_HMD | U_DEVICE_ALLOC_TRACKING_NONE);

	struct psvr2_hmd *hmd = U_DEVICE_ALLOCATE(struct psvr2_hmd, flags, PSVR2_HMD_INPUT_COUNT, 1);
	if (hmd == NULL) {
		return NULL;
	}
	hmd->camera_shared_fd = -1;
	hmd->last_rp_probe_ns = 0;
	hmd->gaze_image_shared_fd = -1;

	snprintf(hmd->base.tracking_origin->name, XRT_TRACKING_NAME_LEN, "PS VR2 Tracking");
	hmd->base.tracking_origin->type = XRT_TRACKING_TYPE_EXTERNAL_SLAM;
	hmd->base.tracking_origin->initial_offset = (struct xrt_pose)XRT_POSE_IDENTITY;

	if (os_mutex_init(&hmd->data_lock) != 0) {
		PSVR2_ERROR(hmd, "Failed to init data mutex!");
		goto cleanup;
	}

	hmd->data_lock_initialized = true;

	if (os_thread_helper_init(&hmd->usb_thread) != 0) {
		PSVR2_ERROR(hmd, "Failed to initialise threading");
		goto cleanup;
	}

	m_relation_history_create(&hmd->slam_relation_history);

	if (!psvr2_usb_open(hmd, xpdev)) {
		goto cleanup;
	}

	// This list should be ordered, most preferred first.
	size_t idx = 0;
	hmd->base.hmd->blend_modes[idx++] = XRT_BLEND_MODE_OPAQUE;
	hmd->base.hmd->blend_mode_count = idx;

	u_device_populate_function_pointers(&hmd->base, psvr2_hmd_get_tracked_pose, psvr2_hmd_destroy);

	hmd->base.update_inputs = psvr2_hmd_update_inputs;
	hmd->base.get_view_poses = psvr2_hmd_get_view_poses;
	hmd->base.get_presence = psvr2_get_presence;
	hmd->base.get_brightness = psvr2_get_brightness;
	hmd->base.set_brightness = psvr2_set_brightness;
	hmd->base.set_output = psvr2_hmd_set_output;
	hmd->base.get_compositor_info = psvr2_hmd_get_compositor_info;
	hmd->base.begin_feature = psvr2_begin_feature;
	hmd->base.end_feature = psvr2_end_feature;
	hmd->base.get_face_tracking = psvr2_get_face_tracking;

	hmd->pose = (struct xrt_pose)XRT_POSE_IDENTITY;
	hmd->log_level = debug_get_log_option_psvr2_log();
	hmd->T_imu_head = (struct xrt_pose){
	    .position = {.x = 0.000247f, .y = -0.000273f, .z = 0.104826f},
	    .orientation = XRT_QUAT_IDENTITY,
	};

	// About four seconds, enough to bridge a gap in the headset's poses.
	m_ff_vec3_f32_alloc(&hmd->ff_gyro, 8192);
	m_ff_vec3_f32_alloc(&hmd->ff_accel, 8192);

	// Before USB starts, since that feeds it.
	if (debug_get_bool_option_psvr2_lighthouse_sync()) {
		create_lighthouse_sync(hmd);
	}

	// Print name.
	snprintf(hmd->base.str, XRT_DEVICE_NAME_LEN, "PS VR2 HMD");
	snprintf(hmd->base.serial, XRT_DEVICE_NAME_LEN, "PS VR2 HMD S/N");

	// Setup input.
	hmd->base.name = XRT_DEVICE_PSVR2;
	hmd->base.device_type = XRT_DEVICE_TYPE_HMD;
	hmd->base.inputs[PSVR2_HMD_INPUT_HEAD_POSE].name = XRT_INPUT_GENERIC_HEAD_POSE;
	hmd->base.inputs[PSVR2_HMD_INPUT_FUNCTION_BUTTON].name = XRT_INPUT_PSVR2_SYSTEM_CLICK;
	hmd->base.inputs[PSVR2_HMD_INPUT_EYE_GAZE_POSE].name = XRT_INPUT_GENERIC_EYE_GAZE_POSE;
	hmd->base.inputs[PSVR2_HMD_INPUT_FB_FACE_TRACKING2_VISUAL].name = XRT_INPUT_FB_FACE_TRACKING2_VISUAL;
	hmd->base.inputs[PSVR2_HMD_INPUT_HTC_EYE_FACE_TRACKING].name = XRT_INPUT_HTC_EYE_FACE_TRACKING;
	hmd->base.inputs[PSVR2_HMD_INPUT_ANDROID_FACE_TRACKING].name = XRT_INPUT_ANDROID_FACE_TRACKING;

	hmd->base.outputs[0].name = XRT_OUTPUT_NAME_PSVR2_HAPTIC;

	hmd->base.binding_profiles = psvr2_binding_profiles;
	hmd->base.binding_profile_count = ARRAY_SIZE(psvr2_binding_profiles);

	hmd->base.supported.orientation_tracking = true;
	hmd->base.supported.position_tracking = true;
	hmd->base.supported.presence = true;
	hmd->base.supported.brightness_control = true;
	hmd->base.supported.compositor_info = true;
	hmd->base.supported.eye_gaze = true;
	hmd->base.supported.face_tracking = true;

	// Set up display details
	// refresh rate
	hmd->base.hmd->screens[0].nominal_frame_interval_ns = time_s_to_ns(1.0f / 120.0f);
	hmd->base.compute_distortion = psvr2_compute_distortion;

	struct xrt_hmd_parts *parts = hmd->base.hmd;
	parts->distortion.models = XRT_DISTORTION_MODEL_COMPUTE;
	parts->distortion.preferred = XRT_DISTORTION_MODEL_COMPUTE;

	// This default matches the default lens separation
	hmd->ipd_mm = 65;

	hmd->info.display.w_pixels = 4000;
	hmd->info.display.h_pixels = 2040;
	hmd->info.display.w_meters = 0.13f;
	hmd->info.display.h_meters = 0.07f;
	hmd->info.lens_horizontal_separation_meters = 0.13f / 2.0f;
	hmd->info.lens_vertical_position_meters = 0.07f / 2.0f;
	// These need to be set to avoid an error, but the fovs
	// computed further down are preferred.
	hmd->info.fov[0] = (float)(106.0 * (M_PI / 180.0));
	hmd->info.fov[1] = (float)(106.0 * (M_PI / 180.0));

	if (!u_device_setup_split_side_by_side(&hmd->base, &hmd->info)) {
		PSVR2_ERROR(hmd, "Failed to setup basic device info");
		goto cleanup;
	}

	psvr2_setup_distortion_and_fovs(hmd);

	u_distortion_mesh_fill_in_compute(&hmd->base);

	/* Before USB transfers start, as the status callback uses it. */
	if (!psvr2_see_through_start(hmd)) {
		PSVR2_ERROR(hmd, "Could not start the see-through worker");
		goto cleanup;
	}

	const struct xrt_pose slam_correction_pose = SLAM_POSE_CORRECTION;
	hmd->slam_correction_pose = slam_correction_pose;

	for (int i = 0; i < 4; i++) {
		u_sink_debug_init(&hmd->debug_sinks[i]);
	}

	u_var_add_root(hmd, "PS VR2 HMD", true);
	u_var_add_pose(hmd, &hmd->pose, "pose");
	u_var_add_pose(hmd, &hmd->slam_correction_pose, "SLAM correction pose");
	{
		hmd->slam_correction_set_btn.cb = (void (*)(void *))set_slam_correction;
		hmd->slam_correction_set_btn.ptr = hmd;
		u_var_add_button(hmd, &hmd->slam_correction_set_btn, "Set");
	}
	{
		hmd->slam_correction_reset_btn.cb = (void (*)(void *))reset_slam_correction;
		hmd->slam_correction_reset_btn.ptr = hmd;
		u_var_add_button(hmd, &hmd->slam_correction_reset_btn, "Reset");
	}

	u_var_add_gui_header(hmd, NULL, "Last IMU data");
	u_var_add_ro_u32(hmd, &hmd->last_imu_vts_us, "VTS Timestamp");
	u_var_add_ro_i64_ns(hmd, &hmd->last_imu_vts_ns, "VTS Timestamp (ns)");
	u_var_add_ro_i64_ns(hmd, &hmd->hw2mono_vts, "hw2mono_vts");
	u_var_add_u16(hmd, &hmd->last_imu_ts, "Timestamp");
	u_var_add_ro_vec3_f32(hmd, &hmd->last_accel, "accel");
	u_var_add_ro_vec3_f32(hmd, &hmd->last_gyro, "gyro");

	u_var_add_gui_header(hmd, NULL, "Last SLAM data");
	u_var_add_ro_u32(hmd, &hmd->last_slam_vts_us, "VTS Timestamp");
	u_var_add_ro_i64_ns(hmd, &hmd->last_slam_vts_ns, "VTS Timestamp (ns)");
	u_var_add_pose(hmd, &hmd->last_slam_pose, "Pose");

	u_var_add_gui_header(hmd, NULL, "Status");
	u_var_add_u8(hmd, &hmd->dprx_status, "HMD Display Port RX status");
	u_var_add_ro_i32(hmd, (int32_t *)&hmd->proximity_sensor, "HMD Proximity");
	u_var_add_bool(hmd, &hmd->function_button, "HMD Function button");
	u_var_add_u8(hmd, &hmd->ipd_mm, "HMD IPD (mm)");

	u_var_add_f32(hmd, &hmd->brightness, "Brightness");
	hmd->brightness_btn.cb = (void (*)(void *))update_brightness;
	hmd->brightness_btn.ptr = hmd;
	u_var_add_button(hmd, &hmd->brightness_btn, "Set Brightness");

	if (psvr2_see_through_enabled(hmd)) {
		hmd->see_through_btn.cb = (void (*)(void *))psvr2_see_through_toggle;
		hmd->see_through_btn.ptr = hmd;
		u_var_add_button(hmd, &hmd->see_through_btn, "Toggle see-through");
	}

	u_var_add_gui_header(hmd, NULL, "Camera data");
	{
		hmd->camera_enable_btn.cb = (void (*)(void *))toggle_camera_enable;
		hmd->camera_enable_btn.ptr = hmd;
		u_var_add_button(hmd, &hmd->camera_enable_btn, "Disable camera streams");

		hmd->camera_mode_btn.cb = (void (*)(void *))cycle_camera_mode;
		hmd->camera_mode_btn.ptr = hmd;
		char label[32];
		snprintf(label, sizeof(label), "Camera Mode 0x%x", hmd->camera_mode);
		u_var_add_button(hmd, &hmd->camera_mode_btn, label);
	}
	for (int i = 0; i < 3; i++) {
		char name[32];
		sprintf(name, "Substream %d", i);
		u_var_add_sink_debug(hmd, &hmd->debug_sinks[i], name);
	}
	u_var_add_sink_debug(hmd, &hmd->debug_sinks[3], "BC4 right / Mode 1 stream");

	u_var_add_gui_header(hmd, NULL, "Logging");
	u_var_add_log_level(hmd, &hmd->log_level, "log_level");

	float initial_brightness = debug_get_float_option_psvr2_default_brightness();
	if (!isfinite(initial_brightness)) {
		initial_brightness = 1.0f;
	}
	initial_brightness = CLAMP(initial_brightness, 0.0f, 1.0f);
	if (!set_brightness(hmd, initial_brightness)) {
		PSVR2_WARN(hmd, "Failed to set initial brightness");
	}
	hmd->brightness = initial_brightness;

	struct pkt_firmware_info firmware_info;
	if (get_firmware_info(hmd, &firmware_info)) {
		snprintf(hmd->base.serial, XRT_DEVICE_NAME_LEN, "%.*s", (int)sizeof(firmware_info.pcb_id),
		         firmware_info.pcb_id);

		PSVR2_INFO(hmd, "Headset has firmware version of %08x", __le32_to_cpu(firmware_info.version));
	} else {
		PSVR2_WARN(hmd, "Failed to get device firmware info, serial number will not be correct.");
	}

	// Start USB communications
	hmd->usb_complete = 0;
	if (os_thread_helper_start(&hmd->usb_thread, psvr2_usb_thread, hmd) != 0) {
		PSVR2_ERROR(hmd, "Failed to start USB thread");
		goto cleanup;
	}

	if (!psvr2_usb_start(hmd)) {
		PSVR2_ERROR(hmd, "Failed to submit USB transfers");
		goto cleanup;
	}

	if (debug_get_bool_option_psvr2_experimental_hmd_haptics()) {
		if (os_thread_helper_init(&hmd->haptic_thread) != 0 ||
		    os_thread_helper_start(&hmd->haptic_thread, psvr2_haptic_thread, hmd) != 0) {
			PSVR2_ERROR(hmd, "Could not start experimental HMD haptics worker");
			goto cleanup;
		}
		PSVR2_WARN(hmd, "Experimental HMD haptics enabled; intensity scale is unverified");
	}

	return &hmd->base;

cleanup:
	psvr2_hmd_destroy(&hmd->base);
	return NULL;
}
