import csv, math, bisect
from pathlib import Path
ROOT=Path(__file__).parent
with (ROOT/'path.csv').open() as f:
    PATH=[tuple(float(r[k]) for k in ('x','y')) for r in csv.DictReader(f)]
with (ROOT/'traffic_light.csv').open() as f:
    LIGHTS=list(csv.DictReader(f))
HOME=PATH[0]
STOPS=PATH[100:-100:100]
DIST=[0.0]
for a,b in zip(PATH,PATH[1:]): DIST.append(DIST[-1]+math.dist(a,b))
INDEX={p:i for i,p in enumerate(PATH)}
def position(goal,f):
    end=INDEX[goal]; distance=DIST[end]*max(0,min(1,f)); i=min(end-1,max(0,bisect.bisect_right(DIST,distance)-1))
    if end==0: return HOME
    a,b=PATH[i],PATH[i+1]; t=(distance-DIST[i])/(DIST[i+1]-DIST[i]) if DIST[i+1]>DIST[i] else 0
    return tuple(x+(y-x)*t for x,y in zip(a,b))
