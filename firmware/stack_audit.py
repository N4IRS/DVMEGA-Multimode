#!/usr/bin/env python3
"""Conservative AVR linked-code stack estimate for this exact candidate.
Sum every PUSH, prologue stack-frame allocation and RCALL .+0 in each
function, then follow direct call/tail-jump chains. Assumes no nested IRQ
and the compiler jump table helper only jumps within its caller (inspect
manually). Not a general AVR analyzer.
"""
import re, sys
from functools import lru_cache
from collections import defaultdict
s=open(sys.argv[1]).read(); funcs={}; cur=None
for line in s.splitlines():
 m=re.match(r'^([0-9a-f]+) <(.+)>:',line)
 if m: cur=int(m[1],16);funcs[cur]=[m[2],[]];continue
 m=re.match(r'^\s*([0-9a-f]+):\s+(?:[0-9a-f]{2} )+\s*([a-z]+)\s*(.*)',line)
 if m and cur is not None:funcs[cur][1].append((int(m[1],16),m[2],m[3]))
frames={}; graph=defaultdict(set)
for addr,(name,ins) in funcs.items():
 size=0
 for pc,op,arg in ins:
  if op=='push':size+=1
  if op=='rcall' and arg.startswith('.+0 '):size+=2;continue
  if op in ('icall','eicall','eijmp','ijmp') and name!='__tablejump2__':raise SystemExit('Unresolved indirect control flow '+name)
  if op in ('call','rcall','jmp','rjmp'):
   m=re.search(r'(?:^|;\s*)0x([0-9a-f]+)',arg)
   if m:
    target=int(m[1],16)
    if target in funcs and target!=addr:graph[addr].add(target)
    elif target==addr and op in ('call','rcall'):raise SystemExit('recursive call '+name)
 # AVR GCC allocates a frame with the in r28,SPL / in r29,SPH /
 # (sbiw r28,K | subi r28,K + sbc r29) / out SPH,SPL prologue. Count only
 # that window; sbiw/adiw on Y inside the body is pointer arithmetic.
 for i,(pc,op,arg) in enumerate(ins):
  if not (op=='in' and 'r28' in arg and '0x3d' in arg):continue
  if i+1>=len(ins) or not (ins[i+1][1]=='in' and 'r29' in ins[i+1][2] and '0x3e' in ins[i+1][2]):continue
  for pc2,op2,arg2 in ins[i+2:i+10]:
   if op2=='sbiw' and arg2.startswith('r28,'):
    size+=int(re.search(r'0x([0-9a-f]+)',arg2)[1],16)
   elif op2=='subi' and arg2.startswith('r28,'):
    size+=int(re.search(r'0x([0-9a-f]+)',arg2)[1],16)
   elif op2=='out' and arg2.startswith('0x3d,'):
    break
  break
 frames[addr]=size
@lru_cache(None)
def bound(a):
 choices=[(0,[])]
 for b in graph[a]:
  n,path=bound(b);choices.append((n,path))
 n,path=max(choices,key=lambda x:x[0]);return frames[a]+2+n,[(funcs[a][0],frames[a]+2)]+path
roots={n:a for a,(n,_) in funcs.items() if n in ('main','__vector_2','__vector_18')}
for n,a in roots.items():print(n,bound(a))
fg=bound(roots['main'])[0];irq=max(bound(roots[x])[0] for x in ('__vector_2','__vector_18'));print('conservative foreground + non-nested interrupt:',fg+irq,'bytes; includes 2-byte return address at each node')
