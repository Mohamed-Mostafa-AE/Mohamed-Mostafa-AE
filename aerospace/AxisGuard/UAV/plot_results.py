from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
R=Path(__file__).resolve().parent/'RESULTS'
modes=['PD','PID','PID-AW']; colors=['#6b7280','#ba354f','#166b85']
plt.rcParams.update({'font.size':10,'axes.spines.top':False,'axes.spines.right':False,'svg.fonttype':'none'})
def read(prefix,mode):return np.genfromtxt(R/f'{prefix}_{mode}.csv',delimiter=',',names=True)
fig,axes=plt.subplots(2,2,figsize=(10,6),sharex=True)
for mode,c in zip(modes,colors):
 a=read('case1',mode)
 for ax,y in zip(axes.flat,[a['x'],a['z'],np.rad2deg(a['theta']),a['F_L']+a['F_R']]):
  ax.plot(a['time_s'],y,label=mode,color=c,lw=1.6)
axes[0,0].plot(a['time_s'],a['target_x'],'k--',lw=.8,label='Reference')
axes[0,1].plot(a['time_s'],a['target_z'],'k--',lw=.8)
axes[1,1].axhline(17.,color='#444',ls='--',lw=.8,label='Total thrust cap')
for ax,lab in zip(axes.flat,['Horizontal position (m)','Altitude (m)','Pitch (deg)','Total thrust (N)']):
 ax.set_ylabel(lab);ax.grid(alpha=.2)
axes[0,0].legend(frameon=False,ncol=2);axes[1,1].legend(frameon=False)
for ax in axes[1]:ax.set_xlabel('Time (s)')
fig.suptitle('Coupled nonlinear multirotor response — fixed heavy/gust case');fig.tight_layout();fig.savefig(R/'coupled-response.svg');plt.close(fig)
fig,axes=plt.subplots(2,2,figsize=(10,6))
for mode,c in zip(modes,colors):
 a=read('stress',mode)
 axes[0,0].plot(a['time_s'],a['z'],label=mode,color=c,lw=1.5)
 axes[0,1].plot(a['time_s'],a['iz'],label=mode,color=c,lw=1.5)
 axes[1,0].plot(a['time_s'],a['F_L']+a['F_R'],label=mode,color=c,lw=1.5)
axes[0,0].plot(a['time_s'],a['target_z'],'k--',lw=.8,label='Reference');axes[0,0].legend(frameon=False,ncol=2)
axes[1,0].axhline(17,color='#444',ls='--',lw=.8,label='Total thrust cap')
axes[1,0].legend(frameon=False)
for ax,lab in zip((axes[0,0],axes[0,1],axes[1,0]),('Altitude (m)','Integral acceleration z (m/s²)','Total thrust (N)')):
 ax.set_ylabel(lab);ax.set_xlabel('Time (s)');ax.grid(alpha=.2)
data=np.genfromtxt(R/'trial_metrics.csv',delimiter=',',names=True,dtype=None,encoding='utf8')
vals=[data['tail_max_error_m'][(data['case']>=2)&(data['controller']==m)] for m in modes]
bp=axes[1,1].boxplot(vals,tick_labels=modes,patch_artist=True,showfliers=True)
for box,c in zip(bp['boxes'],colors):box.set_facecolor(c);box.set_alpha(.35)
axes[1,1].axhline(.4,color='#444',ls='--',lw=.8,label='Tail-error criterion')
axes[1,1].legend(frameon=False);axes[1,1].set_ylabel('Tail max tracking error (m)');axes[1,1].grid(alpha=.2)
fig.suptitle('Saturation stress experiment and paired uncertainty ensemble');fig.tight_layout();fig.savefig(R/'stress-and-uncertainty.svg');plt.close(fig)
