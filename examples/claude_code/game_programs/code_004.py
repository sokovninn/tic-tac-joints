import sys;sys.path.insert(0,'/work')
from lib import *
exec(open('/work/draw.py').read().replace('from lib import *',''))
CTR=np.load('/work/grid.npy').mean(0)
X(arm,0,0,shift=tuple(CTR-CC),h=0.010,dz=0.001)
park(arm)