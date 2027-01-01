"""Planar nonlinear multirotor control benchmark; simulation only.

Coordinates x horizontal, z upward, theta positive tilts thrust towards +x.
State [x,z,vx,vz,theta,q,F_L,F_R,ix,iz,i_theta]. Forces are aggregate
left/right rotor pair thrusts (N), not individual motor speeds.
"""
from pathlib import Path
import csv, json
import numpy as np
from scipy.integrate import solve_ivp
from scipy.stats import binomtest

OUT=Path(__file__).resolve().parent/'RESULTS'
OUT.mkdir(exist_ok=True)
G=9.81; M=1.2; J=.025; ARM=.18; FMAX=10.; MOTOR=.035
DT=.01; END=28.
KPX,KDX,KIX=1.4,2.1,.32
KPZ,KDZ,KIZ=3.0,3.0,.75
KPT,KDT,KIT=64.,13.,16.
THMAX=np.deg2rad(25.)
# Parameters: mass, pitch inertia, drag-x, drag-z, motor time constant,
# max pair thrust, constant force bias, gust amplitude, disturbance phase
NOM=np.array([M,J,.18,.23,MOTOR,FMAX,0.,0.,0.])
MODES=('PD','PID','PID-AW')

def reference(t):
    # Set-point test, common for all policies; no trajectory optimization.
    if t<2: return np.array([0.,1.])
    if t<12: return np.array([2.,2.])
    if t<21: return np.array([-1.,1.4])
    return np.array([0.,1.6])

def stress_reference(t):
    # A deliberately demanding altitude command with finite thrust limit.
    if t<2: return np.array([0.,1.])
    if t<9: return np.array([0.,7.])
    return np.array([0.,2.])

def disturbance(t,p):
    # A bounded smooth gust in world x, plus constant force bias.
    gust=np.where((t>=5)&(t<=10),p[:,7]*np.sin(np.pi*(t-5)/5)**2,0.)
    # Secondary oscillating wind in second half, smooth window.
    gust+=np.where((t>=15)&(t<=20),.45*p[:,7]*np.sin(2*np.pi*(t-15)/5+p[:,8])*np.sin(np.pi*(t-15)/5)**2,0.)
    return p[:,6]+gust

def plant(t,s,u,p):
    x,z,vx,vz,th,q,fl,fr=s.T
    mass,iy,cx,cz,motor,cap,*_=p.T
    thrust=fl+fr
    return np.column_stack((vx,vz,(thrust*np.sin(th)-cx*vx+disturbance(t,p))/mass,
        (thrust*np.cos(th)-cz*vz)/mass-G,q,
        (ARM*(fr-fl)-.008*q)/iy,(u[:,0]-fl)/motor,(u[:,1]-fr)/motor))

def controller(s,ip,r,p,mode):
    # Controller uses nominal M,J; actuator capacity supplied as known limit.
    # Constants are study assumptions, not flight-tuned values.
    x,z,vx,vz,th,q,*_=s.T
    ex,ez=r[0]-x,r[1]-z
    ax=KPX*ex-KDX*vx+ip[:,0]
    az=KPZ*ez-KDZ*vz+ip[:,1]
    fz=np.maximum(.5,M*(G+az))
    phi=np.clip(np.arctan2(M*ax,fz),-THMAX,THMAX)
    total=fz/np.cos(phi)
    ephi=phi-th
    tau=J*(KPT*ephi-KDT*q+ip[:,2])
    raw=np.column_stack((.5*(total-tau/ARM),.5*(total+tau/ARM)))
    u=np.clip(raw,0,p[:,5,None])
    mask=(np.abs(raw-u)>1e-9).any(axis=1) | (np.abs(np.arctan2(M*ax,fz))>THMAX) | (M*(G+az)<.5)
    idi=np.column_stack((KIX*ex,KIZ*ez,KIT*ephi))
    idi[mode==0]=0
    aw=mode==2
    feasible=u.sum(axis=1)
    # Back calculation from attainable command, not actual lagged thrust.
    attainable_ax=feasible*np.sin(phi)/M
    attainable_az=feasible*np.cos(phi)/M-G
    attainable_tau=ARM*(u[:,1]-u[:,0])
    idi[aw]+=np.column_stack((1.5*(attainable_ax-ax),1.5*(attainable_az-az),3.0*(attainable_tau-tau)/J))[aw]
    return u,idi,phi,mask

def initial(p,theta=None):
    s=np.zeros((len(p),8));s[:,1]=1
    s[:,6:8]=p[:,0,None]*G/2
    if theta is not None:s[:,4]=theta
    return s,np.zeros((len(p),3))

def advance(t,s,ip,r,p,mode,substeps=2):
    u,idi,phi,mask=controller(s,ip,r,p,mode)
    h=DT/substeps
    for k in range(substeps):
        ts=t+k*h
        a=plant(ts,s,u,p);b=plant(ts+h/2,s+h*a/2,u,p)
        c=plant(ts+h/2,s+h*b/2,u,p);d=plant(ts+h,s+h*c,u,p)
        s=s+h*(a+2*b+2*c+d)/6
    return s,ip+DT*idi,u,phi,mask

def run(p,mode,theta=None,substeps=2,ref_fn=reference):
    s,ip=initial(p,theta)
    data=[]
    for i in range(round(END/DT)+1):
        t=i*DT;r=ref_fn(t)
        u,_,phi,mask=controller(s,ip,r,p,mode)
        data.append(np.column_stack((s,ip,u,phi,mask,np.repeat(r[None,:],len(p),axis=0))))
        if i<round(END/DT): s,ip,*_=advance(t,s,ip,r,p,mode,substeps)
    a=np.array(data)
    assert np.isfinite(a).all(), 'Nonfinite state'
    assert a[:,:,6:8].min()>=-1e-9
    assert np.all(a[:,:,6:8]<=p[None,:,5,None]+1e-9)
    assert a[:,:,11:13].min()>=0
    assert np.all(a[:,:,11:13]<=p[None,:,5,None]+1e-9)
    return a

def metrics(a):
    e=a[:,:,:2]-a[:,:,-2:]
    rmse=np.sqrt(np.mean(np.sum(e**2,axis=2),axis=0))
    tail=np.max(np.linalg.norm(e[int(26/DT):],axis=2),axis=0)
    tilt=np.max(np.abs(a[:,:,4]),axis=0)*180/np.pi
    ground=np.min(a[:,:,1],axis=0)
    sat=np.mean(a[:,:,14],axis=0)*100
    ok=(tail<.40)&(tilt<35)&(ground>.25)
    return rmse,tail,tilt,ground,sat,ok

def local_linearization(mode):
    # Discrete one-sample Jacobian of the entire unsaturated closed loop,
    # including first-order actuators and integral states. Ignore unused
    # integrators for PD; PD integrator states are not dynamic in that mode.
    p=NOM[None,:];s,ip=initial(p);r=np.array([0.,1.]);w=np.r_[s[0],ip[0]]
    n=8 if mode==0 else 11
    def step(w0):
        y=w.copy();y[:n]=w0
        z,v,*_=advance(0,y[None,:8],y[None,8:],r,p,np.array([mode]))
        return np.r_[z[0],v[0]][:n]
    eye=np.eye(n);eps=1e-6
    A=np.column_stack([(step(w[:n]+eps*e)-step(w[:n]-eps*e))/(2*eps) for e in eye])
    eig=np.linalg.eigvals(A);return np.max(abs(eig)),eig

def validate():
    p=NOM[None,:];s,ip=initial(p)
    assert np.max(abs(plant(0,s,s[:,6:8],p)))<1e-12
    # Independent one held-command integration via adaptive DOP853.
    u=np.array([[5.2,6.1]])
    z=s.copy()
    for k in range(2):
        h=DT/2;t=k*h
        a=plant(t,z,u,p);b=plant(t+h/2,z+h*a/2,u,p);c=plant(t+h/2,z+h*b/2,u,p);d=plant(t+h,z+h*c,u,p)
        z+=h*(a+2*b+2*c+d)/6
    ref=solve_ivp(lambda t,y:plant(t,y[None,:],u,p)[0],(0,DT),s[0],method='DOP853',rtol=1e-12,atol=1e-13).y[:,-1]
    check=float(np.max(abs(z[0]-ref)))
    exact=u[0]+(s[0,6:8]-u[0])*np.exp(-DT/MOTOR)
    motor=float(np.max(abs(z[0,6:8]-exact)))
    assert check<6e-6 and motor<6e-6
    # Disturbed ensemble for test coverage; same controller sampling, refine plant solver.
    p=np.array([NOM,[1.35,.027,.17,.26,.049,9.0,.4,2.0,1.]])
    a=run(p,np.array([2,2]),substeps=2);b=run(p,np.array([2,2]),substeps=4)
    refinement=float(np.max(np.abs(a[:,:,:6]-b[:,:,:6])))
    assert refinement<.001
    poles={}
    for i,m in enumerate(MODES):
        rho,eig=local_linearization(i);assert rho<1
        poles[m]={'spectral_radius':float(rho),'poles':[[float(x.real),float(x.imag)] for x in eig]}
    return {'hover_equilibrium_max_derivative':0.,'adaptive_DOP853_one_step_max_abs_difference':check,
            'exact_motor_one_step_max_error_N':motor,'RK4_substep_refinement_max_state_difference':refinement,'local_discrete_poles':poles}

def main():
    checks=validate()
    rng=np.random.default_rng(20270101)
    # Paired uncertainty samples; no estimated or experimental probabilities.
    n=64;params=np.column_stack((rng.uniform(1.02,1.38,n),rng.uniform(.020,.033,n),
      rng.uniform(.10,.28,n),rng.uniform(.15,.35,n),rng.uniform(.025,.055,n),
      rng.uniform(8.5,10,n),rng.uniform(-.65,.65,n),rng.uniform(.3,2.2,n),rng.uniform(0,2*np.pi,n)))
    scenarios=np.vstack((NOM,[1.35,.030,.20,.30,.05,8.5,.6,2.2,1.],params))
    theta=np.r_[0.,np.deg2rad(12),rng.uniform(-.12,.12,n)]
    p=np.repeat(scenarios,3,axis=0);modes=np.tile(np.arange(3),len(scenarios));angles=np.repeat(theta,3)
    a=run(p,modes,angles)
    rmse,tail,tilt,ground,sat,ok=metrics(a)
    keys=['case','controller','position_rmse_m','tail_max_error_m','peak_tilt_deg','min_altitude_m','limited_command_pct','pass']
    rows=[]
    for i in range(len(p)):rows.append([i//3,MODES[modes[i]],rmse[i],tail[i],tilt[i],ground[i],sat[i],bool(ok[i])])
    with (OUT/'trial_metrics.csv').open('w',newline='') as f:
        w=csv.writer(f);w.writerow(keys);w.writerows(rows)
    np.savetxt(OUT/'scenario_inputs.csv',np.column_stack((np.arange(len(scenarios)),scenarios,theta)),delimiter=',',
       header='case,mass_kg,pitch_inertia_kgm2,drag_x_Ns_m,drag_z_Ns_m,motor_tau_s,max_pair_thrust_N,bias_N,gust_N,phase_rad,initial_pitch_rad',comments='')
    summ={}
    for i,m in enumerate(MODES):
        ids=np.arange(6+i,len(p),3)
        successes=int(ok[ids].sum());ci=binomtest(successes,n).proportion_ci(method='wilson')
        summ[m]={'n':n,'pass':successes,'wilson_95_interval':[ci.low,ci.high],'median_RMSE_m':float(np.median(rmse[ids])),
                 'p95_RMSE_m':float(np.quantile(rmse[ids],.95)),'median_tail_m':float(np.median(tail[ids])),
                 'max_tail_m':float(np.max(tail[ids])),'median_limited_pct':float(np.median(sat[ids]))}
    # Paired bootstrap: same random scenario for each controller. This
    # describes the specified synthetic distribution, not reliability in flight.
    bx=np.random.default_rng(20270102)
    paired={}
    for a0,b0 in [(0,1),(1,2),(0,2)]:
        differences=rmse[6+b0::3]-rmse[6+a0::3]
        draws=bx.integers(0,n,(4000,n))
        boot=np.mean(differences[draws],axis=1)
        paired[f'{MODES[b0]} minus {MODES[a0]}']={'mean_RMSE_difference_m':float(differences.mean()),
             'percentile_bootstrap_95_interval_m':np.quantile(boot,[.025,.975]).tolist()}
    (OUT/'paired_analysis.json').write_text(json.dumps(paired,indent=2))
    # Case 1 is pre-specified, same design case across modes.
    t=np.arange(len(a))*DT;sample=np.arange(0,len(a),10)
    for k in range(3):
        np.savetxt(OUT/f'case1_{MODES[k]}.csv',np.column_stack((t,a[:,3+k,:]))[sample],delimiter=',',fmt='%.9g',
        header='time_s,x,z,vx,vz,theta,q,F_L,F_R,ix,iz,itheta,uL,uR,theta_ref,limited,target_x,target_z',comments='')
    stress_p=np.repeat(np.array([[1.35,.030,.20,.30,.05,8.5,0.,0.,0.]]),3,axis=0)
    stress=run(stress_p,np.arange(3),ref_fn=stress_reference)
    sr,st,sti,sg,ss,so=metrics(stress)
    stress_summ={}
    for k,name in enumerate(MODES):
        stress_summ[name]={'RMSE_m':float(sr[k]),'tail_m':float(st[k]),'min_altitude_m':float(sg[k]),'limited_pct':float(ss[k]),
            'peak_altitude_m':float(stress[:,k,1].max()),'peak_integral_accel_z_m_s2':float(np.max(np.abs(stress[:,k,9])))}
        np.savetxt(OUT/f'stress_{name}.csv',np.column_stack((t,stress[:,k,:]))[sample],delimiter=',',fmt='%.9g',
        header='time_s,x,z,vx,vz,theta,q,F_L,F_R,ix,iz,itheta,uL,uR,theta_ref,limited,target_x,target_z',comments='')
    (OUT/'stress_summary.json').write_text(json.dumps(stress_summ,indent=2))
    print('Saturation stress:',json.dumps(stress_summ,indent=2))
    (OUT/'verification.json').write_text(json.dumps(checks,indent=2))
    (OUT/'summary.json').write_text(json.dumps(summ,indent=2))
    print(json.dumps(summ,indent=2));print('PASS: dynamics, motor solution, refinement, local linearization, actuator bounds')
if __name__=='__main__': main()
