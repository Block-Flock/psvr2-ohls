#!/usr/bin/env python3
"""Test compatibility-mode waiting, transient empty reads and cancellation."""
from pathlib import Path
import subprocess
import tempfile
root=Path(__file__).resolve().parents[1]
s=(root/"src/xrt/drivers/pssense/pssense_driver.c").read_text()
a=s.index("static bool\npssense_wait_for_input_mode(")
b=s.index("\nstatic void *\npssense_run_thread",a)
prefix='#include <assert.h>\n#include <stdbool.h>\n#include <stdint.h>\n#include <stddef.h>\n#include <errno.h>\n#define INPUT_REPORT_ID 0x31\n#define U_TIME_1MS_IN_NS 1000000LL\n#define PSSENSE_TRACE(...) ((void)0)\nstruct pssense_input_report {uint8_t report_id; uint8_t payload[31];};\nstruct pssense_device {int controller_thread;};\nstatic int active, slept, calls, mode;\nstatic bool os_thread_helper_is_running(int *p){(void)p;return active;}\nstatic void os_nanosleep(int64_t n){assert(n==U_TIME_1MS_IN_NS);slept++;if(mode==2)active=0;}\nstatic int pssense_read_packet_data(struct pssense_device *d,uint8_t *buf,size_t size,bool check){\n(void)d;assert(size==sizeof(struct pssense_input_report)&&!check);calls++;\nif(mode==1){return -EIO;}if(mode==2){return -EAGAIN;}\nif(calls==1){return -EAGAIN;}buf[0]=calls==2?0x01:INPUT_REPORT_ID;return (int)size;}\n'
suffix='\nint main(void){struct pssense_device d={0};active=1;assert(pssense_wait_for_input_mode(&d)&&calls==3&&slept==1);\nmode=1;calls=0;active=1;assert(!pssense_wait_for_input_mode(&d)&&calls==1);\nmode=2;calls=0;active=1;assert(!pssense_wait_for_input_mode(&d)&&calls==1);return 0;}\n'
with tempfile.TemporaryDirectory() as directory:
    test=Path(directory)/"test.c"
    binary=Path(directory)/"test"
    test.write_text(prefix+s[a:b]+suffix)
    subprocess.run(["cc","-std=c11","-Wall","-Wextra","-Werror","-O2",str(test),"-o",str(binary)],check=True)
    subprocess.run([str(binary)],check=True)
print("PS Sense startup read loop: OK")
