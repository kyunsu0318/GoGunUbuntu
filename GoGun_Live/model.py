from kcity import HOME, position
from dataclasses import dataclass
from random import Random
from uuid import uuid4

def generate_customer(trigger, points, rng=None):
    if not str(trigger).strip(): raise ValueError("입력값이 필요합니다")
    if not points: raise ValueError("정차 후보가 없습니다")
    rng = rng or Random()
    x, y = rng.choice(points)
    return dict(request_id=str(uuid4()), trigger=str(trigger), x=x, y=y, initial_soc=rng.randint(0,40), frame_id="map")


@dataclass
class Demo:
    goal: tuple = HOME
    limit: int = 80
    initial_soc: int = 20
    start: float = 0
    paid: bool = False
    paid_at: float = 0
    running: bool = False
    def snapshot(self, now):
        t=max(0,now-self.start) if self.running else 0
        phase='idle' if not self.running else 'dispatch' if t<2 else 'driving' if t<20 else 'charging' if t<40 else 'payment'
        f=min(1,max(0,(t-2)/18)); c=min(1,max(0,(t-20)/20)); lane='대기'; signal='—'; obstacle='—'; speed=0
        if phase=='driving':
            lane='검출 (모의)'; signal='녹색 (모의)'; obstacle='없음'; speed=25
            if 7<=t<10: signal='적색 · 정지'; speed=0
            elif 13<=t<16: obstacle='회피 중 (모의)'; speed=12
            f=min(1,max(0,(t-2-max(0,min(t-7,3)))/15))
        if self.paid:
            r=min(1,max(0,(now-self.paid_at)/12)); f=1-r; phase='returning' if r<1 else 'done'; speed=25 if r<1 else 0
        kwh=60*(self.limit-self.initial_soc)/100*c
        x,y=position(self.goal,f)
        return dict(phase=phase,x=x,y=y,speed=speed,soc=round(self.initial_soc+(self.limit-self.initial_soc)*c),progress=c,kwh=kwh,amount=round(kwh*320),power=60 if phase=='charging' else 0,lane=lane,signal=signal,obstacle=obstacle,paid=self.paid)
