"""Ideal, planar two-body phasing example; no external dependencies.
Units: kilometres, seconds, radians. Run: python3 verify.py
"""
import math

MU = 398600.4418
R = 7000.0
R_EARTH = 6378.137
PHASE = math.pi / 6
N = 3
VC = math.sqrt(MU/R)
T0 = 2*math.pi*math.sqrt(R**3/MU)
TP = T0*(1-PHASE/(2*math.pi*N))
A = (MU*(TP/(2*math.pi))**2)**(1/3)
DV = VC-math.sqrt(MU*(2/R-1/A))


def rhs(s):
    x,y,vx,vy = s
    f = -MU/math.hypot(x,y)**3
    return vx,vy,f*x,f*y


def rk4(s,t,steps):
    h=t/steps
    def add(a,b,k):
        return tuple(x+k*y for x,y in zip(a,b))
    for _ in range(steps):
        k1=rhs(s)
        k2=rhs(add(s,k1,h/2))
        k3=rhs(add(s,k2,h/2))
        k4=rhs(add(s,k3,h))
        s=tuple(x+h*(a+2*b+2*c+d)/6 for x,a,b,c,d in zip(s,k1,k2,k3,k4))
    return s


def evaluate(burn,steps=12000):
    v=VC+burn
    a=1/(2/R-v*v/MU)
    period=2*math.pi*math.sqrt(a**3/MU)
    t=N*period
    theta=PHASE+2*math.pi*t/T0
    target=(R*math.cos(theta),R*math.sin(theta),-VC*math.sin(theta),VC*math.cos(theta))
    chaser=rk4((R,0,0,v),t,steps)
    angle=(theta+math.pi)%(2*math.pi)-math.pi
    return dict(a=a,period=period,t=t,angle=math.degrees(angle),
                miss=math.hypot(R-target[0],target[1]),
                numerical_miss=math.hypot(chaser[0]-target[0],chaser[1]-target[1]),
                closure=math.hypot(chaser[0]-R,chaser[1]),
                min_altitude=min(R,2*a-R)-R_EARTH)


if __name__ == '__main__':
    print(f'Circular period: {T0:.3f} s; one burn: {1000*DV:.3f} m/s')
    for name,burn in [('retrograde',-DV),('prograde',DV),('coast',0)]:
        d=evaluate(burn)
        coarse=evaluate(burn,6000)
        print(name, {k:round(v,6) for k,v in d.items()})
        assert d['min_altitude']>0
        assert d['closure']<1e-4, d
        assert abs(d['miss']-d['numerical_miss'])<1e-4
        assert d['closure']<coarse['closure']
    good=evaluate(-DV)
    assert abs(good['angle'])<1e-8 and good['numerical_miss']<1e-4
    print('PASS: analytical / RK4 closure, refinement, and Earth clearance')
