import sys;sys.path.insert(0,'/work')
q=arm.joints()
arm.move({'shoulder_lift':q['shoulder_lift']-10},speed=15)
code='''
from lib import *
exec(open('/work/draw.py').read().replace('from lib import *',''))
G=np.load('/work/grid.npy');CTR=G.mean(0)
U2=(G[1]-G[0]+G[3]-G[2])/2;V2=(G[0]-G[2]+G[1]-G[3])/2
def XX(arm,i,j,h=0.010,dz=0.0025):
    off={'shoulder_pan':0.5,'shoulder_lift':-1.4,'elbow_flex':-3.8,'wrist_flex':0.2,'wrist_roll':0.2}
    c=CTR+i*U2+j*V2
    for d in (np.array([1,1]),np.array([1,-1])):
        a,b=c-h*d,c+h*d
        comp(arm,a,ZT+0.025,off,2,15)
        comp(arm,a,ZT+dz,off,4,5)
        print('start',(tip(arm.joints())-np.r_[a,ZT+dz]).round(4))
        for p0,p1 in ((a,b),(b,a)):
            for t in np.linspace(0,1,11)[1:]:
                go(arm,p0+t*(p1-p0),ZT+dz,off,9,settle=False)
            go(arm,p1,ZT+dz,off,6)
            print((tip(arm.joints())-np.r_[p1,ZT+dz]).round(4))
        go(arm,a,ZT+0.03,off,15)
def park(arm):
    arm.move({'shoulder_lift':-55},speed=25)
    arm.move({'shoulder_pan':-0.3,'shoulder_lift':-60,'elbow_flex':48.6,'wrist_flex':69.7,'wrist_roll':0},speed=30)
'''
open('/work/ox.py','w').write(code)
exec(code)
XX(arm,0,0);park(arm)