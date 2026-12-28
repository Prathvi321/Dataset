from pathlib import Path
import numpy as np,json,math,sys,csv
W=Path('work')
D=Path('GD04-R2')
M=D/'machines'/'machine_003_geneva_drive'
L=D/'parts_library'
Q=D/'validation'
T=D/'training'
def dump(p,x):p.write_text(json.dumps(x,indent=2,ensure_ascii=False,allow_nan=False)+'\n')
def read(p):return json.loads(Path(p).read_text())
def lines(p,rows):p.write_text(''.join(json.dumps(a,ensure_ascii=False,allow_nan=False)+'\n' for a in rows))
def readlines(p):return list(map(json.loads,p.read_text().splitlines()))
def writecsv(p,rows):
 with open(p,'w',newline='') as f:
  w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
items=read(M/'placements.json')
def ref(i):return next(a['part_ref'] for a in items if a['part_number']==i)
def uid(i,k=1):return f'{ref(i)}_{k:02d}'
def entries():return iter(items)
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from kinematics import *
