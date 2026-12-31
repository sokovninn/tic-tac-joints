import sys;sys.path.insert(0,'/work')
code=open('/work/ox.py').read()
a=code.index('        for p0,p1');b=code.index('def park')
code=code[:a]+'''        lag=np.array([0.0028,0.0058])*np.sign(b-a)
        for t in np.linspace(0,1,13):
            go(arm,a+t*(b-a)+lag,ZT+dz,off,8,settle=False)
        go(arm,b+lag,ZT+dz,off,6)
        print((tip(arm.joints())-np.r_[b,ZT+dz]).round(4))
        go(arm,b+lag,ZT+0.03,off,15)
'''+code[b:]
open('/work/ox.py','w').write(code)
exec(code)
XX(arm,1,-1,h=0.011);park(arm)