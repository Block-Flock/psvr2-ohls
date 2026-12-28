#!/usr/bin/env python3
"""Test gaze calibration validation, persistence and USB restore."""
from pathlib import Path
import subprocess
import tempfile
root=Path(__file__).resolve().parents[1]
s=(root/"src/xrt/drivers/psvr2/psvr2.c").read_text()
header=(root/"src/xrt/drivers/psvr2/psvr2_gaze_calibration.h").read_text().replace("#pragma once", "")
a=s.index("static void\npsvr2_save_gaze_calibration(")
b=s.index("\nstatic void LIBUSB_CALL\nvd_xfer_cb",a)
eye=(root/"src/xrt/drivers/psvr2/psvr2_eye.c").read_text()
c=eye.index("static bool\npsvr2_restore_gaze_calibration(")
d=eye.index("\nint\npsvr2_start_gaze_tracking",c)
prefix='#define _GNU_SOURCE\n#include <assert.h>\n#include <stdbool.h>\n#include <stdint.h>\n#include <stdio.h>\n#include <stdlib.h>\n#include <string.h>\n#include <errno.h>\n#include <limits.h>\n#include <fcntl.h>\n#include <sys/stat.h>\n#include <unistd.h>\nstruct psvr2_hmd {uint64_t saved_gaze_calibration_hash;uint32_t saved_gaze_calibration_size;void *dev;};\n#define PSVR2_WARN(...) ((void)0)\n#define PSVR2_INFO(...) ((void)0)\n#define PSVR2_ERROR(...) ((void)0)\n#define LIBUSB_ENDPOINT_OUT 0\n#define PSVR2_GAZE_INTERFACE 5\nstatic int transfer_result, transfer_bytes=-1, transfer_calls;\nstatic int libusb_bulk_transfer(void *dev,int ep,unsigned char *data,int size,int *actual,int timeout) {\n(void)dev;(void)data;assert(ep==5 && timeout==1000);transfer_calls++;*actual=transfer_bytes<0?size:transfer_bytes;return transfer_result;}\nstatic FILE *u_file_open_file_in_config_dir_subpath(const char *dir,const char *name,const char *mode) {(void)dir;(void)name;(void)mode;return NULL;}\nstatic char *u_file_read_content(FILE *f,size_t *size) {assert(fseek(f,0,SEEK_END)==0);long n=ftell(f);assert(n>=0);rewind(f);char *p=malloc((size_t)n+1);assert(p);assert(fread(p,1,(size_t)n,f)==(size_t)n);*size=(size_t)n;return p;}\n'
suffix='\nint main(void){char dir[]="/tmp/psvr2calXXXXXX";assert(mkdtemp(dir));char path[512];\nassert(snprintf(path,sizeof(path),"%s/cal.bin",dir)>0);assert(setenv("PSVR2_GAZE_CALIBRATION_PATH",path,1)==0);\nstruct psvr2_hmd h={0};uint8_t data[40]={0};assert(!psvr2_gaze_calibration_is_valid(data,28));\ndata[16]=2;psvr2_save_gaze_calibration(&h,data,sizeof(data));assert(access(path,F_OK)!=0);int bad=open(path,O_CREAT|O_WRONLY|O_EXCL,0600);assert(bad>=0 && write(bad,data,sizeof(data))==40);close(bad);assert(psvr2_restore_gaze_calibration(&h) && transfer_calls==0);unlink(path);\ndata[12]=1;data[16]=1;psvr2_save_gaze_calibration(&h,data,sizeof(data));assert(access(path,F_OK)!=0);\ndata[16]=2;psvr2_save_gaze_calibration(&h,data,sizeof(data));struct stat st;assert(stat(path,&st)==0 && st.st_size==40 && (st.st_mode&077)==0);\nuint8_t got[40];int fd=open(path,O_RDONLY);assert(fd>=0 && read(fd,got,sizeof(got))==40);close(fd);assert(memcmp(got,data,40)==0);\nassert(psvr2_restore_gaze_calibration(&h) && transfer_calls==1);\ntransfer_bytes=39;assert(!psvr2_restore_gaze_calibration(&h) && transfer_calls==2);transfer_bytes=-1;\ntransfer_result=-1;assert(!psvr2_restore_gaze_calibration(&h) && transfer_calls==3);transfer_result=0;\ndata[39]=99;psvr2_save_gaze_calibration(&h,data,sizeof(data));fd=open(path,O_RDONLY);assert(fd>=0 && read(fd,got,sizeof(got))==40);close(fd);assert(got[39]==99);\nunlink(path);psvr2_save_gaze_calibration(&h,data,sizeof(data));assert(stat(path,&st)==0);unlink(path);rmdir(dir);return 0;}\n'
with tempfile.TemporaryDirectory() as directory:
    test=Path(directory)/"test.c"
    binary=Path(directory)/"test"
    test.write_text(prefix+header+s[a:b]+eye[c:d]+suffix)
    subprocess.run(["cc","-std=c11","-Wall","-Wextra","-Werror","-Wno-unused-parameter","-O2",str(test),"-o",str(binary)],check=True)
    subprocess.run([str(binary)],check=True)
print("PS VR2 gaze calibration persistence and restore: OK")
