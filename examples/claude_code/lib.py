MP='/model/so101_new_calib_camera.xml'

import numpy as np,cv2,json,mujoco
m=mujoco.MjModel.from_xml_path(MP);d=mujoco.MjData(m)
N=['shoulder_pan','shoulder_lift','elbow_flex','wrist_flex','wrist_roll']
def fk(q):
    for n in N: d.qpos[m.joint(n).qposadr[0]]=np.radians(q[n])
    mujoco.mj_forward(m,d)
    g=m.body('gripper').id;c=m.body('wrist_camera').id
    return d.xpos[g].copy(),d.xmat[g].reshape(3,3).copy(),d.xpos[c].copy(),d.xmat[c].reshape(3,3).copy()
def proj(P,C,R,f):
    p=R.T@(P-C); return f*p[:2]/p[2]+[320,240]
def rod(v): return cv2.Rodrigues(np.asarray(v,float))[0]
def lm(res,x,it=60):
    lam=1e-2
    for i in range(it):
        r=res(x);J=np.array([(res(x+1e-6*e)-r)/1e-6 for e in np.eye(len(x))]).T
        while lam<1e9:
            s=np.linalg.solve(J.T@J+lam*np.diag(np.diag(J.T@J)+1e-9),-J.T@r)
            if np.sum(res(x+s)**2)<np.sum(r**2): x=x+s;lam/=5;break
            lam*=10
    return x

x=np.load('/work/x.npy');TIP=x[0:3];ZT=x[5]
gp=x[20:28].reshape(4,2);CC=gp.mean(0)
U=(gp[1]-gp[0]+gp[3]-gp[2])/2;V=(gp[0]-gp[2]+gp[1]-gp[3])/2
def cell(i,j): return CC+i*U+j*V
def tip(q):
    p,M,c,R=fk(q);return p+M@TIP
def ik(xy,z,seed):
    t=np.r_[xy,z]
    def res(a):
        q=dict(zip(N,np.r_[a,0]))
        lo=np.array([-105,-96,-93,-92]);hi=np.array([106,96,93,91])
        return np.r_[(tip(q)-t)*1000,np.maximum(0,a-hi)+np.maximum(0,lo-a),(a[1]+a[2]+a[3]-60)*0.01]
    a=lm(res,np.array(seed,float),40)
    return dict(zip(N,[float(round(v,2)) for v in np.r_[a,0]])),np.linalg.norm(tip(dict(zip(N,np.r_[a,0])))-t)*1000
