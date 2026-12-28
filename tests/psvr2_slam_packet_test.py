#!/usr/bin/env python3
"""Test the actual SLAM callback's signature and length filtering."""
from pathlib import Path
import subprocess
import tempfile
root=Path(__file__).resolve().parents[1]
s=(root / "src/xrt/drivers/psvr2/psvr2.c").read_text()
a=s.index("static void LIBUSB_CALL\nslam_xfer_cb(")
b=s.index("\nstatic void LIBUSB_CALL\ndump_xfer_cb",a)
prefix='#include <assert.h>\n#include <stdbool.h>\n#include <stdint.h>\n#define LIBUSB_CALL\n#define DRV_TRACE_MARKER() ((void)0)\n#define PSVR2_WARN(...) ((void)0)\nstruct psvr2_lighthouse_sync;\nstruct psvr2_hmd {int data_lock; struct psvr2_lighthouse_sync *lighthouse_sync;};\nenum {PSVR2_LH_SL_EMPTY, PSVR2_LH_SL_BAD_SIZE, PSVR2_LH_SL_BAD_MAGIC};\nstatic int dropped;\nstatic double psvr2_lighthouse_sync_callback_stamp(struct psvr2_lighthouse_sync *l){(void)l;return 0;}\nstatic void psvr2_lighthouse_sync_drop(struct psvr2_lighthouse_sync *l,int why){(void)l;(void)why;dropped++;}\nstruct slam_usb_record {unsigned char bytes[512];};\nstruct libusb_transfer {void *user_data; int actual_length; unsigned char *buffer; int length;};\nstatic int processed, submitted, mutex;\nstatic bool psvr2_usb_xfer_continue(struct libusb_transfer *x,const char *n) {(void)x;(void)n;return true;}\nstatic void process_slam_record(struct psvr2_hmd *h,unsigned char *b,int l,double at){(void)h;(void)b;(void)l;(void)at;processed++;}\nstatic void os_mutex_lock(int *p){(void)p;assert(mutex++==0);}\nstatic void os_mutex_unlock(int *p){(void)p;assert(--mutex==0);}\nstatic void psvr2_usb_resubmit(struct libusb_transfer *x){(void)x;assert(mutex==1);submitted++;}\n'
suffix="\nint main(void){struct psvr2_hmd h={0};unsigned char buf[512]={'S','L'};struct libusb_transfer x={&h,512,buf,1024};\nslam_xfer_cb(&x);assert(processed==1 && submitted==1 && mutex==0);\nbuf[1]='X';slam_xfer_cb(&x);assert(processed==1 && submitted==2);\nx.actual_length=20;slam_xfer_cb(&x);assert(processed==1 && submitted==3 && dropped==2);return 0;}\n"
with tempfile.TemporaryDirectory() as directory:
    test=Path(directory)/"test.c"
    binary=Path(directory)/"test"
    test.write_text(prefix+s[a:b]+suffix)
    subprocess.run(["cc","-std=c11","-Wall","-Wextra","-Werror","-O2",str(test),"-o",str(binary)],check=True)
    subprocess.run([str(binary)],check=True)
print("PS VR2 SLAM packet filtering: OK")
