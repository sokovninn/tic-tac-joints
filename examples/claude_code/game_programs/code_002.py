import sys;sys.path.insert(0,'/work')
from lib import *
q=arm.joints()
def wc(q):
    p,M,c,R=fk(q);return c+R@x[16:19],R@rod(x[13:16])
C,R=wc(q);print('tip wrist',proj(tip(q),C,R,x[19]))
WR=rod(x[6:9]);WC=x[9:12]
print('web R/t',proj(np.r_[CC,ZT],WC,WR,x[12]), 'alt', (lambda p:x[12]*p[:2]/p[2]+[320,240])(WR@np.r_[CC,ZT]+WC))
def back(px,C,R,f):
    ray=R@np.r_[(np.array(px)-[320,240])/f,1];return (C+ray*(ZT-C[2])/ray[2])[:2]
for px in [(411,357),(446,357),(382,410),(416,410)]: print('wr',back(px,C,R,x[19]).round(4))
for px in [(465,176),(534,205),(433,213),(502,242)]: print('web',back(px,WC,WR,x[12]).round(4), 'alt', back(px,-WR.T@WC,WR.T,x[12]).round(4))
print(CC,U,V,ZT,TIP)