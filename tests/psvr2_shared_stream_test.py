#!/usr/bin/env python3
"""Test the actual shared-stream file lifecycle with an existing reader."""
from pathlib import Path
import subprocess
import tempfile
root=Path(__file__).resolve().parents[1]
s=(root / "src/xrt/drivers/psvr2/psvr2.c").read_text()
a=s.index("static bool\npsvr2_open_shared_stream(")
b=s.index("\nstatic bool\nensure_shared_camera",a)
prefix='#define _GNU_SOURCE\n#include <assert.h>\n#include <errno.h>\n#include <fcntl.h>\n#include <stdbool.h>\n#include <stdint.h>\n#include <stdio.h>\n#include <stdlib.h>\n#include <string.h>\n#include <sys/file.h>\n#include <sys/mman.h>\n#include <sys/stat.h>\n#include <unistd.h>\nstruct psvr2_hmd {int dummy;};\n#define PSVR2_WARN(h, ...) ((void)(h))\n'
suffix='\nint main(void) {char dir[]="/tmp/psvr2sharedXXXXXX";assert(mkdtemp(dir));\nchar path[512],other[512],link[512];snprintf(path,sizeof(path),"%s/stream",dir);snprintf(other,sizeof(other),"%s/other",dir);snprintf(link,sizeof(link),"%s/link",dir);\nstruct psvr2_hmd h={0};int fd=-1,fd2=-1;void *map=NULL,*map2=NULL;\nassert(psvr2_open_shared_stream(&h,path,4096,"PSVR2CAM",&fd,&map));\nmemcpy(map,"PSVR2CAM",8);__atomic_store_n((uint64_t *)((char *)map+32),2,__ATOMIC_RELEASE);\nstruct stat st;assert(fstat(fd,&st)==0 && st.st_size==4096 && (st.st_mode&077)==0);\nassert(!psvr2_open_shared_stream(&h,path,4096,"PSVR2CAM",&fd2,&map2));\n/* A consumer stays mapped while the first producer closes and another starts.\n * It opens the file itself, like a real one: mapping the producer fd would keep\n * the producer flock held after close. */\nint cfd=open(path,O_RDONLY);assert(cfd>=0);void *consumer=mmap(NULL,4096,PROT_READ,MAP_SHARED,cfd,0);assert(consumer!=MAP_FAILED);close(cfd);\nmunmap(map,4096);close(fd);\nassert(psvr2_open_shared_stream(&h,path,4096,"PSVR2CAM",&fd2,&map2));\nassert((__atomic_load_n((uint64_t *)((char *)consumer+32),__ATOMIC_ACQUIRE)&1)==1);\n__atomic_store_n((uint64_t *)((char *)map2+32),4,__ATOMIC_RELEASE);\nassert(__atomic_load_n((uint64_t *)((char *)consumer+32),__ATOMIC_ACQUIRE)==4);\nmunmap(map2,4096);close(fd2);munmap(consumer,4096);\nint f=open(other,O_CREAT|O_WRONLY|O_EXCL,0644);assert(f>=0 && write(f,"abc",3)==3);close(f);\nassert(!psvr2_open_shared_stream(&h,other,4096,"PSVR2CAM",&fd2,&map2));assert(stat(other,&st)==0 && st.st_size==3 && (st.st_mode & 0777)==0644);\nassert(symlink(other,link)==0);assert(!psvr2_open_shared_stream(&h,link,4096,"PSVR2CAM",&fd2,&map2));\nunlink(link);unlink(other);unlink(path);rmdir(dir);return 0;}\n'
with tempfile.TemporaryDirectory() as directory:
    test=Path(directory)/"test.c"
    binary=Path(directory)/"test"
    test.write_text(prefix+s[a:b]+suffix)
    subprocess.run(["cc","-std=c11","-Wall","-Wextra","-Werror","-O2",str(test),"-o",str(binary)],check=True)
    subprocess.run([str(binary)],check=True)
print("PS VR2 shared-stream restart: OK")
