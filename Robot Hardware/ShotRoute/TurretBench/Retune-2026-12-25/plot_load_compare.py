from pathlib import Path
import csv
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
base=Path(__file__).resolve().parent
series=[('stationary-negative-run-1798258593604.csv','Default: P1.53 I.15 F14.08'),('stationary-negative-gains-run-1798258879476.csv','Rejected: P3.2 I.125 F13.35')]
for path in base.glob('static-pf1450-run-*.csv'):
 if '.summary.' not in path.name:series.append((path.name,'Candidate: P3.2 I.125 F14.50'))
fig,axes=plt.subplots(4,1,figsize=(11,12),sharex=True)
for name,label in series:
 rows=[x for x in csv.DictReader((base/name).open()) if x.get('load_active')=='true' and x['step']=='1']
 if not rows:continue
 t0=int(rows[0]['ms']);t=[(int(x['ms'])-t0)/1000 for x in rows]
 for ax,key in zip(axes,['p_rpm','p_amps','volts','encoder_deg']):ax.plot(t,[float(x[key]) for x in rows],label=label,linewidth=1.2)
axes[0].axhline(3035,color='black',linestyle='--',linewidth=1,label='3035 RPM target')
axes[0].axhspan(3035*.985,3035*1.02,alpha=.08,color='green')
for ax,yl in zip(axes,['Pollen speed (RPM)','Pollen current (A)','Hub supply (V)','Relative E3 angle (deg)']):ax.set_ylabel(yl);ax.grid(alpha=.2)
axes[0].legend(fontsize=8,loc='lower right');axes[-1].set_xlabel('Seconds after wheels start at fixed turret pulse')
fig.suptitle('Fixed negative-angle motor comparison\nEmpty bench; same -50 deg request, Nectar 3245 RPM, conveyor 95%',fontsize=13)
fig.tight_layout(rect=(0,0,1,.96));fig.savefig(base/'load-pidf-comparison.png',dpi=160);fig.savefig(base/'load-pidf-comparison.pdf');print('Saved load comparison plot')
