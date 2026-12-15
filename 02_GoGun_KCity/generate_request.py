import argparse, json
from model import generate_customer
from kcity import STOPS
p=argparse.ArgumentParser()
p.add_argument('trigger')
p.add_argument('--stops', help='JSON file containing {"stops": [{"x":..., "y":...}]}')
a=p.parse_args()
points=STOPS
if a.stops:
    with open(a.stops) as f: points=[(p['x'],p['y']) for p in json.load(f)['stops']]
print(json.dumps(generate_customer(a.trigger,points),ensure_ascii=False))
