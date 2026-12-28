#include "../src/xrt/drivers/pssense/pssense_driver.c"
#include <stdarg.h>
static struct pssense_input_report test_report;
static int fake_result;
static int fake_read(struct os_hid_device *dev, uint8_t *data, size_t size, int ms) {
    (void)dev; (void)ms; if (fake_result <= 0) return fake_result;
    size_t n = (size_t)fake_result < size ? (size_t)fake_result : size;
    memcpy(data, &test_report, n); return fake_result;
}
static int feature_mode, feature_calls;
static int fake_feature(struct os_hid_device *dev, uint8_t report_num, uint8_t *data, size_t size) {
    (void)dev; assert(report_num == CALIBRATION_DATA_FEATURE_REPORT_ID);
    assert(size == sizeof(struct pssense_feature_report));
    if (feature_mode == 4) return 1;
    struct pssense_feature_report report = {0};
    report.report_id = CALIBRATION_DATA_FEATURE_REPORT_ID;
    bool second = (feature_calls % 2) != 0;
    if (feature_mode == 5) second = !second;
    report.part_id = feature_mode == 2 ? CALIBRATION_DATA_PART_ID_1 :
                     (second ? CALIBRATION_DATA_PART_ID_2 : CALIBRATION_DATA_PART_ID_1);
    uint32_t crc = crc32_le(0, &FEATURE_REPORT_CRC32_SEED, 1);
    crc = crc32_le(crc, (uint8_t *)&report, sizeof(report) - 4);
    if (feature_mode == 1 || (feature_mode == 3 && feature_calls == 0)) crc ^= 1;
    report.crc = __cpu_to_le32(crc);
    feature_calls++;
    memcpy(data, &report, sizeof(report));
    return (int)sizeof(report);
}
void u_log_xdev(const char *file, int line, const char *func, enum u_logging_level level, struct xrt_device *dev, const char *format, ...) {
    (void)file;(void)line;(void)func;(void)level;(void)dev;(void)format;
}
void m_imu_3dof_update(struct m_imu_3dof *f, uint64_t ts, const struct xrt_vec3 *a, const struct xrt_vec3 *g) {(void)f;(void)ts;(void)a;(void)g;}
bool m_relation_history_push(struct m_relation_history *h, struct xrt_space_relation const *v, int64_t t) {(void)h;(void)v;(void)t;return true;}
void t_led_sync_mark_latest_sample_applied(struct t_led_sync_refinement *r,timepoint_ns t){(void)r;(void)t;}
static void frame(uint32_t imu, uint32_t device, uint32_t seq) {
    memset(&test_report,0,sizeof(test_report));test_report.report_id=INPUT_REPORT_ID;
    test_report.imu_ticks=__cpu_to_le32(imu);test_report.device_timestamp_ticks=__cpu_to_le32(device);test_report.seq_no=__cpu_to_le32(seq);
    uint32_t crc=crc32_le(0,&INPUT_REPORT_CRC32_SEED,1);crc=crc32_le(crc,(uint8_t *)&test_report,sizeof(test_report)-4);test_report.crc=__cpu_to_le32(crc);
}
int main(void) {
    struct pssense_device h={0}; struct os_hid_device hid={.read=fake_read,.get_feature=fake_feature}; h.hid=&hid;
    assert(os_thread_helper_init(&h.controller_thread)==0);
    fake_result=0;assert(pssense_handle_read(&h));
    fake_result=-EIO;assert(!pssense_handle_read(&h));
    fake_result=1;assert(pssense_handle_read(&h));
    fake_result=sizeof(test_report);frame(0xfffffffd,0xfffffffd,7);assert(pssense_handle_read(&h));
    assert(h.timing.imu_ticks_total==0xfffffffdU && h.state.seq_no==7);
    frame(3,3,8);assert(pssense_handle_read(&h));assert(h.timing.imu_ticks_total==0x100000003ULL && h.state.seq_no==8);
    frame(2,2,9);assert(pssense_handle_read(&h));assert(h.timing.imu_ticks_total==0x100000003ULL && h.state.seq_no==8);
    frame(4,4,9);test_report.crc ^= 1;assert(pssense_handle_read(&h));assert(h.state.seq_no==8);
    struct xrt_input inputs[PSSENSE_INPUT_COUNT] = {0}; h.base.inputs = inputs;
    assert(pssense_device_update_inputs(&h.base) == XRT_SUCCESS);
    for (int i = 0; i < PSSENSE_INPUT_COUNT; i++) assert(inputs[i].timestamp == (int64_t)h.state.timestamp_ns);
    h.state.ps_click = true; h.state.battery_state_valid = true; h.timing.has_clock_offset = true;
    os_thread_helper_lock(&h.controller_thread); pssense_invalidate_input_locked(&h); os_thread_helper_unlock(&h.controller_thread);
    assert(!h.timing.has_clock_offset && !h.state.ps_click && !h.state.battery_state_valid);
    assert(pssense_device_update_inputs(&h.base) == XRT_SUCCESS && !inputs[PSSENSE_INDEX_PS_CLICK].value.boolean);
    bool present = true, charging = false; float charge = 0;
    assert(pssense_get_battery_status(&h.base, &present, &charging, &charge) == XRT_SUCCESS && !present);
    feature_mode=0;feature_calls=0;assert(pssense_get_calibration_data(&h) && feature_calls==2);
    feature_mode=5;feature_calls=0;assert(pssense_get_calibration_data(&h) && feature_calls==2);
    feature_mode=3;feature_calls=0;assert(pssense_get_calibration_data(&h) && feature_calls==4);
    feature_mode=1;feature_calls=0;assert(!pssense_get_calibration_data(&h) && feature_calls==6);
    feature_mode=2;feature_calls=0;assert(!pssense_get_calibration_data(&h) && feature_calls==6);
    feature_mode=4;feature_calls=0;assert(!pssense_get_calibration_data(&h));
    os_thread_helper_destroy(&h.controller_thread);return 0;
}
