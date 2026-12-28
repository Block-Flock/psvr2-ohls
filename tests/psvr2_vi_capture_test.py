#!/usr/bin/env python3
"""Test the actual VI capture routine with synthetic records and filesystem."""
from pathlib import Path
import subprocess
import tempfile
root = Path(__file__).resolve().parents[1]
source = (root / "src/xrt/drivers/psvr2/psvr2.c").read_text()
start = source.index("static void\ncapture_vi_record_once(")
end = source.index("\nstatic void LIBUSB_CALL\nimg_xfer_cb", start)
prefix = '#define _GNU_SOURCE\n#include <assert.h>\n#include <stdbool.h>\n#include <stdint.h>\n#include <stdio.h>\n#include <stdlib.h>\n#include <string.h>\n#include <errno.h>\n#include <fcntl.h>\n#include <sys/stat.h>\n#include <unistd.h>\nstruct psvr2_hmd { bool vi_capture_attempted; };\nstatic const char *test_path;\nstatic const char *debug_get_option_psvr2_vi_capture_path(void) { return test_path; }\n#define PSVR2_WARN(h, ...) ((void)(h))\n#define PSVR2_INFO(h, ...) ((void)(h))\n'
suffix = '\nint main(void) {\nchar directory[] = "/tmp/psvr2viXXXXXX"; assert(mkdtemp(directory));\nchar path[256]; assert(snprintf(path, sizeof(path), "%s/frame", directory) > 0); test_path=path;\nstruct psvr2_hmd h={0}; uint8_t frame[256]={0}; frame[0]=\'V\'; frame[1]=\'I\'; frame[16]=6;\ncapture_vi_record_once(&h, frame, 17); assert(!h.vi_capture_attempted && access(path,F_OK)!=0);\nframe[16]=5; capture_vi_record_once(&h, frame, sizeof(frame)); assert(!h.vi_capture_attempted);\nframe[16]=6; capture_vi_record_once(&h, frame, sizeof(frame)); assert(h.vi_capture_attempted);\nstruct stat st; assert(stat(path,&st)==0 && st.st_size==256 && (st.st_mode & 077)==0);\nint fd=open(path,O_RDONLY); assert(fd>=0); uint8_t output[256]; assert(read(fd,output,sizeof(output))==256); close(fd); assert(memcmp(frame,output,256)==0);\nh.vi_capture_attempted=false; frame[18]=7; capture_vi_record_once(&h,frame,sizeof(frame)); assert(h.vi_capture_attempted);\nfd=open(path,O_RDONLY); assert(fd>=0 && read(fd,output,sizeof(output))==256); close(fd); assert(output[18]==0);\nunlink(path); rmdir(directory); return 0; }\n'
with tempfile.TemporaryDirectory() as directory:
    test = Path(directory) / "capture.c"
    binary = Path(directory) / "capture"
    test.write_text(prefix + source[start:end] + suffix)
    subprocess.run(["cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-O2", str(test), "-o", str(binary)], check=True)
    subprocess.run([str(binary)], check=True)
print("PS VR2 VI one-shot capture: OK")
