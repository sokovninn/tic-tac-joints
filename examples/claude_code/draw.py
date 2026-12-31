
from lib import *
def go(arm,xy,z,off,speed=15,n=1,settle=True):
    q,e=ik(xy,z,[0,20,0,40])
    cmd={k:q[k]+off[k] for k in q}
    arm.move(cmd,speed=speed,settle=settle)
def comp(arm,xy,z,off,it=3,speed=10):
    for i in range(it):
        go(arm,xy,z,off,speed)
        q,e=ik(xy,z,[0,20,0,40]);m=arm.joints()
        for k in q: off[k]=float(np.clip(off[k]+0.8*(q[k]-m[k]),-7,7))
    return tip(arm.joints())-np.r_[xy,z]

def X(arm,i,j,dz=0.004,h=0.010,off=None):
    off=off or {'shoulder_pan':0.5,'shoulder_lift':-1.4,'elbow_flex':-3.8,'wrist_flex':0.2,'wrist_roll':0.2}
    c=cell(i,j)
    for d in (np.array([1,1]),np.array([1,-1])):
        a,b=c-h*d,c+h*d
        comp(arm,a,ZT+0.025,off,2,15)
        comp(arm,a,ZT+dz,off,3,6)
        for t in np.linspace(0,1,9)[1:]:
            go(arm,a+t*(b-a),ZT+dz,off,8,settle=t==1)
        print('end err',(tip(arm.joints())-np.r_[b,ZT+dz]).round(4))
        go(arm,b,ZT+0.03,off,15)
    return off
def park(arm):
    arm.move({'shoulder_pan':-20,'shoulder_lift':-57,'elbow_flex':46,'wrist_flex':75,'wrist_roll':0},speed=30)

def X(arm,i,j,dz=0.004,h=0.011,shift=(0,0)):
    off={'shoulder_pan':0.5,'shoulder_lift':-1.4,'elbow_flex':-3.8,'wrist_flex':0.2,'wrist_roll':0.2}
    c=cell(i,j)+shift
    for d in (np.array([1,1]),np.array([1,-1])):
        a,b=c-h*d,c+h*d
        comp(arm,a,ZT+0.025,off,2,15)
        comp(arm,a,ZT+dz,off,4,6)
        errs=[]
        for t in np.linspace(0,1,9)[1:]:
            e=comp(arm,a+t*(b-a),ZT+dz,off,2,8)
            errs.append((e*1000).round(1).tolist())
        print(errs)
        go(arm,b,ZT+0.03,off,15)

def X(arm,i,j,dz=0.0035,h=0.012,shift=(0,0)):
    off={'shoulder_pan':0.5,'shoulder_lift':-1.4,'elbow_flex':-3.8,'wrist_flex':0.2,'wrist_roll':0.2}
    c=cell(i,j)+shift
    for d in (np.array([1,1]),np.array([1,-1])):
        a,b=c-h*d,c+h*d
        comp(arm,a,ZT+0.025,off,2,15)
        comp(arm,a,ZT+dz,off,3,5)
        for t in np.linspace(0,1,13)[1:]:
            go(arm,a+t*(b-a),ZT+dz,off,9,settle=False)
        go(arm,b,ZT+dz,off,6)
        print((tip(arm.joints())-np.r_[b,ZT+dz]).round(4))
        go(arm,b,ZT+0.03,off,15)
