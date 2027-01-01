"""Single-axis spacecraft body torque model; separate from quaternion PD.
SI units. Piecewise constant torque over each sample interval. Positive
body torque causes opposite wheel momentum change. No hardware data.
"""
from pathlib import Path
import csv, numpy as np
from scipy.integrate import solve_ivp
from common import OUT

J, KP, KD, KI = .025, .010, .042, .001
TMAX, HMAX = .003, .018
TARGET = np.deg2rad(60)
DIST = 2.5e-5
KAW = 1.0  # per second; integrator state is torque

def simulate(mode, dt):
    state = np.zeros(4)  # angle, angular rate, integral torque, wheel momentum
    rows = []
    for n in range(round(45/dt)+1):
        t = n*dt
        theta, w, z, h = state
        r = TARGET if t >= 1 else 0.
        d = DIST if t >= 12 else 0.
        e = r-theta
        raw = KP*e-KD*w+z
        # From h_next=h-tau*dt and |h_next| <= HMAX:
        lo=max(-TMAX,(h-HMAX)/dt)
        hi=min(TMAX,(h+HMAX)/dt)
        tau=np.clip(raw,lo,hi)
        rows.append([t,theta,w,z,h,r,tau,raw,d])
        zdot = 0. if mode=='PD' else KI*e
        if mode=='PID-AW':
            zdot += KAW*(tau-raw)
        a=(tau+d)/J
        state += [w*dt+.5*a*dt*dt,a*dt,zdot*dt,-tau*dt]
    return np.array(rows)

def metrics(a):
    t,theta,w,z,h,r,tau,raw,d=a.T
    return dict(overshoot_deg=float(np.rad2deg(max(0,theta.max()-TARGET))),
        final_error_deg=float(np.rad2deg(TARGET-theta[-1])),
        iae_rad_s=float(np.trapezoid(abs(r-theta),t)),
        peak_torque_Nm=float(max(abs(tau))),
        peak_momentum_Nms=float(max(abs(h))),
        saturation_s=float(np.sum(abs(tau-raw)>1e-9)*(t[1]-t[0])))

def main():
    # Stable unsaturated linear PID characteristic: J*s^3+KD*s^2+KP*s+KI.
    poles=np.roots([J,KD,KP,KI])
    assert np.all(poles.real<0)
    modes=['PD','PID','PID-AW']
    output=[]
    for mode in modes:
        coarse=simulate(mode,.01)
        fine=simulate(mode,.005)
        m=metrics(fine)
        assert m['peak_torque_Nm']<=TMAX+1e-12
        assert m['peak_momentum_Nms']<=HMAX+1e-12
        assert np.max(abs(coarse[:,1]-fine[::2,1]))<.003
        # Exact discrete conservation for the specified disturbance.
        t,theta,w,z,h,r,tau,raw,d=fine.T
        assert np.max(abs(J*w+h-DIST*np.maximum(t-12,0)))<1e-10
        assert np.isfinite(fine).all()
        output.append(dict(mode=mode,**m))
        np.savetxt(OUT/(mode+'.csv'),fine[::20],delimiter=',',
                   header='time_s,theta_rad,rate_rad_s,integral_Nm,wheel_Nms,target_rad,body_torque_Nm,raw_torque_Nm,disturbance_Nm',comments='')
        print(mode,m)
    # Independent continuous linear no-saturation check for a small step:
    # Compare solve_ivp to the closed-form steady-state torque balance.
    ref=.01
    def rhs(t,y):
        theta,w,z=y
        return [w,(KP*(ref-theta)-KD*w+z+DIST)/J,KI*(ref-theta)]
    y=solve_ivp(rhs,(0,200),[0,0,0],rtol=1e-10,atol=1e-12).y
    assert abs(y[0,-1]-ref)<1e-7 and abs(y[2,-1]+DIST)<1e-8
    with open(OUT/'pid_metrics.csv','w',newline='') as f:
        wr=csv.DictWriter(f,fieldnames=output[0].keys());wr.writeheader();wr.writerows(output)
    print('PASS: stable linear PID, actuator/momentum bounds, conservation, timestep refinement and linear equilibrium')
if __name__=='__main__': main()
