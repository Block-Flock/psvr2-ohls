#!/usr/bin/env python3
"""Exercise type-6 gaze record filtering and bounded shared publication."""
from pathlib import Path
import subprocess
import tempfile
root=Path(__file__).resolve().parents[1]
s=(root/"src/xrt/drivers/psvr2/psvr2.c").read_text()
a=s.index("static void\npublish_gaze_image(")
b=s.index("\nstatic void\nprocess_bc4_frame",a)
prefix='#include <assert.h>\n#include <stdbool.h>\n#include <stdint.h>\n#include <string.h>\n#include <stdlib.h>\n#define PSVR2_GAZE_IMAGE_XFER_SIZE 80256u\nstruct psvr2_gaze_shared_header {uint8_t magic[8];uint32_t version,header_size,width,height,frame_size,pixels_offset;uint64_t sequence,timestamp_ns;uint8_t reserved[16];};\nstruct psvr2_hmd {void *gaze_image_shared_map;};\nstatic int ensures;\nstatic bool ensure_gaze_image_shared(struct psvr2_hmd *h){(void)h;ensures++;return true;}\nstatic uint64_t os_monotonic_get_ns(void){return 123456;}\n'
suffix="\nint main(void){size_t n=PSVR2_GAZE_IMAGE_XFER_SIZE;unsigned char *in=calloc(1,n+512),*mem=calloc(1,64+n+16);assert(in&&mem);\nmemset(mem+64+n,0xa5,16);struct psvr2_hmd h={.gaze_image_shared_map=mem};struct psvr2_gaze_shared_header *hdr=(void*)mem;\nin[0]='V';in[1]='I';in[16]=5;publish_gaze_image(&h,in,n);assert(ensures==0 && hdr->sequence==0);\nin[16]=6;publish_gaze_image(&h,in,n-1);assert(ensures==0 && hdr->sequence==0);\nin[16]=6;in[17]=1;publish_gaze_image(&h,in,n);assert(ensures==0);\nin[17]=0;in[256]=0x7b;publish_gaze_image(&h,in,n);assert(ensures==1 && hdr->sequence==2 && hdr->timestamp_ns==123456 && mem[64+256]==0x7b);\nin[256]=0x33;publish_gaze_image(&h,in,n+512);assert(ensures==2 && hdr->sequence==4 && mem[64+256]==0x33);\nfor(int i=0;i<16;i++){assert(mem[64+n+i]==0xa5);}free(in);free(mem);return 0;}\n"
with tempfile.TemporaryDirectory() as directory:
    test=Path(directory)/"test.c"
    binary=Path(directory)/"test"
    test.write_text(prefix+s[a:b]+suffix)
    subprocess.run(["cc","-std=c11","-Wall","-Wextra","-Werror","-O2",str(test),"-o",str(binary)],check=True)
    subprocess.run([str(binary)],check=True)
print("PS VR2 type-6 gaze publication: OK")
