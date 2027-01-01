from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as p
root=Path(__file__).parent
p.rcParams.update({'font.size':10,'axes.spines.top':False,'axes.spines.right':False,'svg.fonttype':'none'})
fig,ax=p.subplots(2,1,figsize=(8.4,5.4),sharex=True)
for name,color in [('PD','#626c75'),('PID','#ba3b41'),('PID-AW','#176b82')]:
 a=np.loadtxt(root/'AxisGuard/RESULTS'/f'{name}.csv',skiprows=1,delimiter=',')
 ax[0].plot(a[:,0],np.rad2deg(a[:,1]),label=name,color=color)
 ax[1].plot(a[:,0],a[:,6]*1000,label=name,color=color)
ax[0].plot(a[:,0],np.rad2deg(a[:,5]),color='black',ls='--',lw=1,label='Setpoint')
ax[0].set_ylabel('Attitude (deg)');ax[0].set_title('Single-axis attitude response / 60° command');ax[0].legend(ncol=4,frameon=False)
ax[1].axhline(3,color='#999',ls=':');ax[1].axhline(-3,color='#999',ls=':');ax[1].set_ylabel('Body torque (mN·m)');ax[1].set_xlabel('Time (s)')
for x in ax:x.grid(alpha=.2)
fig.tight_layout();fig.savefig(root/'AxisGuard/RESULTS/pid-response.svg');p.close(fig)
a=np.genfromtxt(root/'AeroMorph/RESULTS/load_study.csv',delimiter=',',names=True,dtype=None,encoding='utf8')
fig,ax=p.subplots(figsize=(8.4,4.2))
for f,c in [(1.,'#626c75'),(1.1,'#176b82'),(1.15,'#ba3b41')]:
 s=a[(a['lift_scale']==f)&(a['Fourier_terms']==159)&(a['semispan_stations']==641)]
 ax.plot(s['wall_mm'],s['stress_MPa'],'o-',color=c,label=f'{f:.2f}× lift')
ax.axhline(100,ls='--',color='#555',label='Stress budget');ax.axvline(.931739,color='#777',ls=':',label='Mass-cap wall')
ax.set(xlabel='Spar wall thickness (mm)',ylabel='Equivalent root stress (MPa)',title='Coupled wing-spar model / grid 159 × 641')
ax.legend(frameon=False,ncol=2);ax.grid(alpha=.2);fig.tight_layout();fig.savefig(root/'AeroMorph/RESULTS/load-response.svg')
