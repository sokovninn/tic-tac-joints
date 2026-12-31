import sys;sys.path.insert(0,'/work')
from lib import *
exec(open('/work/draw.py').read().replace('from lib import *',''))
q=arm.joints();p,M,c,R=fk(q);C=c+R@x[16:19];R=R@rod(x[13:16])
def back(px):
    ray=R@np.r_[(np.array(px)-[320,240])/x[19],1];return (C+ray*(ZT-C[2])/ray[2])[:2]
G=np.array([back(p) for p in [(465,100),(515,81),(458,174),(505,156)]]);print(G.round(4))
np.save('/work/grid.npy',G)
CTR=G.mean(0);print('centre',CTR, 'old',CC)
X(arm,0,0,shift=tuple(CTR-CC),h=0.010)
park(arm)
arm.show(arm.look('wrist'),'w')