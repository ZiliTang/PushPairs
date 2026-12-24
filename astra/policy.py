"""Physics-based push search. See README.md for build instructions."""
from ctypes import CDLL, c_int, c_double, c_void_p, POINTER
from pathlib import Path
import os
lib = CDLL(str(Path(__file__).with_name('push.so')))
def fn(name,ret,*args):
    f=getattr(lib,name)
    f.restype=ret
    f.argtypes=list(args)
    return f
ptr=POINTER(c_double)
new=fn("make",c_void_p,ptr)
drop=fn("drop",None,c_void_p)
advance=fn("advance",None,c_void_p,ptr,c_int,ptr,ptr)
plan=fn("plan",c_int,c_void_p,ptr,c_int,c_int,ptr)

def arr(x):
    x=list(x)
    return (c_double*len(x))(*x)

def polys(items):
    yield len(items)
    for p in items:
        yield len(p)
        for v in p:yield from v

def scene(obs):
    yield from obs['size']
    yield from polys(obs['walls'])
    yield len(obs['objects'])
    for item in obs['objects']:
        yield item['mass']
        yield from polys(item['parts'])
        g=item['goal']
        if g is None:yield from (0,0,0,0,0)
        elif g['kind']=='circle':yield from (1,*g['center'],g['radius'],0)
        else:yield from (2,*g['center'],*g['half'])

def state(obs):
    return arr(obs['robot']+[x for o in obs['objects'] for x in o['state']])

class Policy:
    def __init__(self):
        self.handle=None
        self.queue=[]
    def __del__(self):
        if self.handle:drop(self.handle)
    def act(self,obs):
        if not self.handle:self.handle=new(arr(scene(obs)))
        if not self.queue:
            actions=(c_double*(2*obs['limit']))()
            n=plan(self.handle,state(obs),obs['step'],obs['limit'],actions)
            self.queue=[(actions[2*k],actions[2*k+1]) for k in range(n-1,-1,-1)]
        return self.queue.pop() if self.queue else (0,0)
