#!/usr/bin/env python3
"""Exercise the Sense driver's actual 32-bit clock unwrapping."""
from pathlib import Path
import subprocess
import tempfile
root=Path(__file__).resolve().parents[1]
s=(root/"src/xrt/drivers/pssense/pssense_driver.c").read_text()
a=s.index("static bool\npssense_clock_step(")
b=s.index("\nstatic bool\npssense_handle_read",a)
prefix='#include <assert.h>\n#include <stdbool.h>\n#include <stdint.h>\n#include <limits.h>\n'
suffix='\nint main(void){uint32_t d=0;\nassert(pssense_clock_step(0xf0000000u,0,false,&d) && d==0xf0000000u);\nassert(pssense_clock_step(110,100,true,&d) && d==10);\nassert(pssense_clock_step(3,0xfffffffdu,true,&d) && d==6);\nassert(!pssense_clock_step(99,100,true,&d));\nassert(pssense_clock_step(100,100,true,&d) && d==0);\nreturn 0;}\n'
with tempfile.TemporaryDirectory() as directory:
    test=Path(directory)/"test.c"
    binary=Path(directory)/"test"
    test.write_text(prefix+s[a:b]+suffix)
    subprocess.run(["cc","-std=c11","-Wall","-Wextra","-Werror","-O2",str(test),"-o",str(binary)],check=True)
    subprocess.run([str(binary)],check=True)
print("PS Sense clock unwrapping: OK")
