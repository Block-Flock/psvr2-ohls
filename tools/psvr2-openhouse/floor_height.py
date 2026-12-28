#!/usr/bin/env python3
"""Manual STAGE height only. Commands never start/stop a service."""
import argparse
import contextlib
import ctypes as C
import fcntl
import json
import math
import os
from pathlib import Path
import sys
import tempfile

STAGE = 3
FLOAT = C.c_float
class Quat(C.Structure):
    _fields_ = [(i, FLOAT) for i in 'xyzw']
class Vec3(C.Structure):
    _fields_ = [(i, FLOAT) for i in 'xyz']
class Pose(C.Structure):
    _fields_ = [('orientation', Quat), ('position', Vec3)]

def limited_y(value):
    if type(value) not in (float, int) or not -3 <= value <= 3:
        raise ValueError('STAGE Y must be finite and within ±3 metres')
    return float(value)

def validate(p):
    q = p.orientation
    if not .995 <= q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w <= 1.005:
        raise ValueError('invalid STAGE rotation')
    if not all(map(math.isfinite, [p.position.x, p.position.z])):
        raise ValueError('invalid STAGE position')
    limited_y(p.position.y)

def library_path():
    prefix = Path(os.environ.get('PSVR2_ROOT', Path.home()/'psvr2-lhsync'))/'install'
    for sub in ['lib', 'lib64', 'lib/x86_64-linux-gnu']:
        paths = sorted((prefix/sub).glob('libmonado.so*'))
        if paths:
            return str(paths[0])
    raise ValueError('no libmonado.so under $PSVR2_ROOT/install; use --lib /absolute/path')

class Live:
    def __init__(self, path):
        if not os.path.isabs(path):
            raise ValueError('--lib requires an absolute path')
        self.lib = l = C.CDLL(path)
        ptr = C.c_void_p
        uptr = C.POINTER(C.c_uint32)
        for name, result, args in [
            ('mnd_api_get_version', None, [uptr]*3),
            ('mnd_root_create', C.c_int, [C.POINTER(ptr)]),
            ('mnd_root_destroy', None, [C.POINTER(ptr)]),
            ('mnd_root_get_reference_space_offset', C.c_int, [ptr,C.c_int,C.POINTER(Pose)]),
            ('mnd_root_set_reference_space_offset', C.c_int, [ptr,C.c_int,C.POINTER(Pose)])]:
            fn = getattr(l, name); fn.restype = result; fn.argtypes = args
        v = [C.c_uint32() for _ in range(3)]
        l.mnd_api_get_version(*(C.byref(n) for n in v))
        if v[0].value != 1 or v[1].value < 3:
            raise ValueError('libmonado API 1.3+ (major 1) required')
        self.root = ptr()
        self.check(l.mnd_root_create(C.byref(self.root)), 'connect')
        if not self.root:
            raise ValueError('connect returned no root')
    @staticmethod
    def check(code, action):
        if code:
            raise ValueError(f'libmonado {action}: {code}; check service/capability. For a failed write, read back with show.')
    def get(self):
        p = Pose()
        self.check(self.lib.mnd_root_get_reference_space_offset(self.root, STAGE, C.byref(p)), 'get STAGE')
        validate(p)
        return p
    def set(self, pose):
        validate(pose)
        self.check(self.lib.mnd_root_set_reference_space_offset(self.root, STAGE, C.byref(pose)), 'set STAGE')
    def close(self):
        if self.root:
            self.lib.mnd_root_destroy(C.byref(self.root))

def saved(path):
    if path.is_symlink(): raise ValueError('state must not be a symlink')
    if not path.exists(): return None
    if not path.is_file(): raise ValueError('state is not a regular file')
    with path.open('rb') as f: raw=f.read(1025)
    if len(raw)>1024: raise ValueError('oversized state')
    s=json.loads(raw)
    if type(s) is not dict or set(s) != {'v','space','y_m','original_y_m'} or type(s['v']) is not int or s['v']!=1 or s['space'] != 'STAGE':
        raise ValueError('bad floor state')
    return limited_y(s['y_m']), limited_y(s['original_y_m'])

def save(path, y, original):
    with tempfile.NamedTemporaryFile(dir=path.parent, delete=False, mode='w') as f:
        tmp=Path(f.name)
        try:
            json.dump(dict(v=1,space='STAGE',y_m=y,original_y_m=original),f,allow_nan=False)
            f.write('\n'); f.flush(); os.fsync(f.fileno())
        except BaseException:
            tmp.unlink(missing_ok=True); raise
    try: os.replace(tmp,path)
    finally: tmp.unlink(missing_ok=True)

@contextlib.contextmanager
def locked(path):
    path.parent.mkdir(mode=0o700,parents=True,exist_ok=True)
    fd=os.open(path.with_suffix('.lock'),os.O_RDWR|os.O_CREAT|os.O_NOFOLLOW,0o600)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        yield
    finally: os.close(fd)

def change(live, path, action, step):
    if not math.isfinite(step) or not 0 < step <= .1:
        raise ValueError('step must be >0 and <=0.10 metre')
    with locked(path):
        state=saved(path)
        if action=='apply' and state is None: return None
        p=live.get()
        before=old=p.position.y
        if state: goal,old=state
        if action=='up': goal=before+step
        elif action=='down': goal=before-step
        elif action=='reset':
            if not state: raise ValueError('no original Y saved')
            goal=old
        elif action!='apply': raise ValueError('unknown action')
        goal=limited_y(goal)
        if abs(before-goal)>1e-6:
            p.position.y=goal
            live.set(p)
            after=live.get().position.y
            if abs(after-goal)>1e-4:
                raise ValueError('STAGE Y readback mismatch; not saved; inspect with show')
        else: after=before
        if action != 'apply':
            save(path,after,old)
        return after

def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--lib',help='libmonado.so from your running build')
    parser.add_argument('--step',type=float,default=.02,help='metres; default 0.02')
    parser.add_argument('command',choices=['show','up','down','interactive','reset','apply'])
    a=parser.parse_args(argv)
    base=Path(os.environ.get('XDG_CONFIG_HOME') or Path.home()/'.config')
    if not base.is_absolute(): raise ValueError('XDG_CONFIG_HOME must be absolute')
    path=base/'monado/floor_offset.json'
    if a.command=='apply' and saved(path) is None:
        print('No saved floor height; unchanged.'); return 0
    with contextlib.closing(Live(a.lib or library_path())) as live:
        if a.command=='interactive':
            print('STAGE floor; move only while stationary. + up, - down, r restore original, q quit.')
        while True:
            cmd=a.command
            if cmd=='interactive':
                print(f'STAGE Y: {live.get().position.y:.3f} m')
                try: key=input('[+/-/r/q] ').strip()
                except EOFError: break
                if key=='q': break
                cmd={'+':'up','-':'down','r':'reset'}.get(key)
                if not cmd: continue
            if cmd=='show': y=live.get().position.y
            else: y=change(live,path,cmd,a.step)
            if y is not None: print(f'STAGE Y: {y:.3f} m')
            if a.command!='interactive': break
    return 0

if __name__=='__main__':
    try: sys.exit(main())
    except (OSError, ValueError, AttributeError, RecursionError) as e:
        print('floor_height:',e,file=sys.stderr); sys.exit(1)
