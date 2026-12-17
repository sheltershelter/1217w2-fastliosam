"""All sizes are 30 cm cells. Time is scan time in seconds."""
import math
FULL=[100,100,-50,-50]
class Window:
 def __init__(self):
  self.last=None;self.reset()
 def reset(self):
  self.size=FULL;self.pending=None;self.code='full';self.turn=0;self.band=0
 def update(self,t,v,w,protect=False):
  gap=self.last is not None and not 0<t-self.last<=.35
  self.last=t
  if protect or gap or not all(map(math.isfinite,(v,w))) or v<.08:
   self.reset();return FULL
  if v<.14 and self.code=='full':
   self.pending=None;return FULL
  if v>=.9:self.band=2
  elif self.band==2 and v>=.8:pass
  elif v>=.4:self.band=1
  elif v<.32:self.band=0
  elif self.band==2:self.band=1
  if abs(w)>=.10:self.turn=1 if w>0 else -1
  elif abs(w)<.06 or w*self.turn<0:self.turn=0
  if self.turn:
   target=[80,80,-30,-40+10*self.turn]
  else:target=[60+10*self.band,60,-20,-30]
  if self.size==target:
   self.pending=None;return self.size
  # Preserve the union until the same requested contraction lasts 0.5 s.
  def extent(s):return [-s[2],s[0]+s[2],-s[3],s[1]+s[3]]
  a,b,c,d=map(max,extent(self.size),extent(target))
  union=[a+b,c+d,-a,-c]
  if union==target:
   self.size=target;self.pending=None
  elif not self.pending or self.pending[0]!=target:
   self.pending=(target,t);self.size=union
  elif t-self.pending[1]>=.5-1e-7:
   self.size=target;self.pending=None
  else:self.size=union
  self.code='full' if self.size==FULL else 'active'
  return self.size
