#!/usr/bin/env python3
"""Exercise opt-in calibration dumps using the driver function."""
from pathlib import Path
import subprocess
import tempfile
root = Path(__file__).resolve().parents[1]
source = (root / "src/xrt/drivers/psvr2/psvr2.c").read_text()
start = source.index("static void\npsvr2_dump_vd_entry_once(")
end = source.index("\n/* A configured path opts in", start)
prefix = '#define _GNU_SOURCE\n#include <assert.h>\n#include <stdbool.h>\n#include <stdint.h>\n#include <stdio.h>\n#include <stdlib.h>\n#include <string.h>\n#include <errno.h>\n#include <limits.h>\n#include <fcntl.h>\n#include <sys/stat.h>\n#include <unistd.h>\n#define ARRAY_SIZE(x) (sizeof(x)/sizeof((x)[0]))\nstruct psvr2_hmd { int unused; };\nstatic const char *test_dir;\nstatic const char *debug_get_option_psvr2_vd_capture_dir(void) { return test_dir; }\n#define PSVR2_WARN(h, ...) ((void)(h))\n#define PSVR2_INFO(h, ...) ((void)(h))\n'
suffix = '\nint main(void) { char directory[]="/tmp/psvr2vdXXXXXX"; assert(mkdtemp(directory));\nchar path[512]; struct psvr2_hmd h={0}; const uint8_t data[]={1,2,3};\ntest_dir=NULL; psvr2_dump_vd_entry_once(&h, 10, data, sizeof(data));\ntest_dir=directory; psvr2_dump_vd_entry_once(&h,10,data,sizeof(data));\nassert(snprintf(path,sizeof(path),"%s/psvr2-vd-entry-0a.bin",directory)>0); struct stat st;\nassert(stat(path,&st)==0 && (st.st_mode&077)==0 && st.st_size==3);\nint fd=open(path,O_RDONLY); uint8_t got[3]; assert(fd>=0 && read(fd,got,3)==3); close(fd); assert(memcmp(data,got,3)==0);\nunlink(path); assert(snprintf(path,sizeof(path),"%s/psvr2-vd-entry-0b.bin",directory)>0);\nfd=open(path,O_CREAT|O_WRONLY|O_EXCL,0600); assert(fd>=0 && write(fd,"X",1)==1); close(fd);\npsvr2_dump_vd_entry_once(&h,11,data,sizeof(data)); assert(stat(path,&st)==0 && st.st_size==1);\nunlink(path); rmdir(directory); return 0; }\n'
with tempfile.TemporaryDirectory() as directory:
    test = Path(directory) / "dump.c"
    binary = Path(directory) / "dump"
    test.write_text(prefix + source[start:end] + suffix)
    subprocess.run(["cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-O2", str(test), "-o", str(binary)], check=True)
    subprocess.run([str(binary)], check=True)
print("PS VR2 calibration capture: OK")
