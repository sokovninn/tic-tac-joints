print(arm.joints());print(np.load('/work/x.npy'));print(np.load('/work/shift.npy'));print(np.load('/work/roll.npy'))
import sys;sys.path.insert(0,'/work')
arm.show(arm.look('webcam'),'w');arm.show(arm.look('wrist'),'wr')