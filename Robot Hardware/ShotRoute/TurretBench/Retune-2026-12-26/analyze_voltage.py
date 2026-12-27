"""Compare controlled empty-load runs; do not infer a shot compensation fit."""
from pathlib import Path
import csv, json, statistics, math
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

BASE=Path(__file__).resolve().parent
RUNS=[('Baseline gains','post-cable-parallel-run-1798342970310.csv'),
      ('Candidate gains','post-cable-candidate-run-1798343175421.csv'),
      ('Candidate wide angles','post-cable-wide-run-1798343292231.csv')]

def med(rows,key):
    return statistics.median(float(r[key]) for r in rows) if rows else math.nan

def corr(rows):
    if len(rows)<10:return None
    v=np.array([float(r['volts']) for r in rows]);e=np.array([float(r['p_rpm'])-3035 for r in rows])
    if np.std(v)<.02 or np.std(e)<1:return None
    return float(np.corrcoef(v,e)[0,1])

records=[];run_records=[]
fig,axes=plt.subplots(3,3,figsize=(15,9),sharex='col',constrained_layout=True)
for col,(label,name) in enumerate(RUNS):
    rows=list(csv.DictReader((BASE/name).open()))
    active=[r for r in rows if int(r['step'])>0]
    idle=[r for r in rows if int(r['step'])==0]
    if idle:
        last=max(int(r['step_ms']) for r in idle)
        idle=[r for r in idle if int(r['step_ms'])>=last-500]
    pre_v=med(idle,'volts')
    t0=int(active[0]['ms'])
    t=np.array([(int(r['ms'])-t0)/1000 for r in active])
    for key in ['v0','v1']:
        axes[0,col].plot(t,[float(r[key]) for r in active],label=key)
    axes[0,col].axhline(10.5,color='r',ls=':',label='bench protection threshold')
    axes[0,col].set_title(label)
    axes[1,col].plot(t,[float(r['p_rpm']) for r in active],label='Pollen measured')
    axes[1,col].axhline(3035,color='k',ls='--',label='3035 target')
    axes[2,col].plot(t,[float(r['n_rpm']) for r in active],label='Nectar measured')
    axes[2,col].axhline(3245,color='k',ls='--',label='3245 target')
    steady_all=[]
    for step in sorted({int(r['step']) for r in active}):
        q=[r for r in active if int(r['step'])==step]
        end=max(int(r['step_ms']) for r in q)
        tail=[r for r in q if int(r['step_ms'])>=end-2000]
        final=[r for r in q if int(r['step_ms'])>=end-500]
        startup=[r for r in q if int(r['step_ms'])<=2000]
        steady=[r for r in q if int(r['step_ms'])>=5000]
        steady_all+=steady
        acquired=[int(r['step_ms']) for r in q if r['acquired']=='true']
        band=[int(r['step_ms']) for r in q if 3035*.985<=float(r['p_rpm'])<=3035*1.02]
        spread=max(float(r['encoder_deg']) for r in final)-min(float(r['encoder_deg']) for r in final)
        z=dict(run=name,profile=label,step=step,goal_deg=float(q[0]['goal_deg']),
               start_type='cold start' if step==1 else 'already spinning',pre_spin_v=pre_v,
               min_v=min(float(r['volts']) for r in q),
               startup_2s_min_v=min(float(r['volts']) for r in startup),
               steady_v=med(tail,'volts'),steady_p_rpm=med(tail,'p_rpm'),steady_n_rpm=med(tail,'n_rpm'),
               p_error_pct=(med(tail,'p_rpm')/3035-1)*100,n_error_pct=(med(tail,'n_rpm')/3245-1)*100,
               first_p_speed_band_ms=min(band) if band else None,
               acquired_ms=min(acquired) if acquired else None,
               final_angle_error_deg=med(final,'encoder_deg')-float(q[0]['goal_deg']),
               final_angle_spread_deg=spread,still_settling=spread>.30,
               steady_voltage_rpm_error_pearson=corr(steady),steady_samples=len(steady))
        records.append(z)
        begin=(int(q[0]['ms'])-t0)/1000
        for ax in axes[:,col]:ax.axvline(begin,color='gray',alpha=.3)
        axes[0,col].text(begin+.1,10.58,str(z['goal_deg'])+' deg',fontsize=7,rotation=90)
    run_records.append(dict(run=name,profile=label,pre_spin_v=pre_v,
                            min_v=min(float(r['volts']) for r in active),
                            steady_voltage_rpm_error_pearson=corr(steady_all),
                            steady_samples=len(steady_all)))
    axes[2,col].set_xlabel('Seconds from first combined command')
    for ax in axes[:,col]:ax.grid(alpha=.2)
axes[0,0].set_ylabel('Hub voltage (V)');axes[1,0].set_ylabel('Pollen RPM');axes[2,0].set_ylabel('Nectar RPM')
axes[0,0].legend(fontsize=7);axes[1,0].legend(fontsize=7);axes[2,0].legend(fontsize=7)
fig.suptitle('Empty combined-load tests: voltage, RPM and turret changes\nDifferent profiles / changing battery; observational comparison, not a voltage compensation fit')
fig.savefig(BASE/'voltage-rpm-comparison.png',dpi=150)
fig.savefig(BASE/'voltage-rpm-comparison.pdf')
with (BASE/'voltage-test-summary.csv').open('w',newline='') as f:
    w=csv.DictWriter(f,fieldnames=list(records[0]));w.writeheader();w.writerows(records)
(BASE/'voltage-test-summary.json').write_text(json.dumps(dict(runs=run_records,steps=records),indent=2))
lines=['# Voltage and combined-test correlation','',
       'All trials are EMPTY mechanism tests, not ball-launch or scoring trials. Both hub readings are logged; table voltage is their minimum.',
       'Baseline gains: P 3.2/.075/0/13.45; N 1.53/.15/0/14.08. Candidate: P 3.2/.25/0/14.5; N 3.2/.25/0/14.08. All runs stagger Nectar by300ms while turret/Pollen preparation overlaps.',
       'Candidate harness also services pending turret corrections each loop; differences in aiming time cannot be attributed solely to PIDF or voltage.','',
       '| Profile | Goal | State | Minimum V | Steady V | P RPM | N RPM | Ready ms | Final angle error |',
       '| --- | ---: | --- | ---: | ---: | ---: | ---: | ---: | ---: |']
for z in records:
    ready=str(z['acquired_ms']) if z['acquired_ms'] is not None else 'not acquired'
    error=f"{z['final_angle_error_deg']:+.2f}"+(' (still moving)' if z['still_settling'] else '')
    lines.append(f"| {z['profile']} | {z['goal_deg']:.0f} | {z['start_type']} | {z['min_v']:.3f} | {z['steady_v']:.3f} | {z['steady_p_rpm']:.0f} | {z['steady_n_rpm']:.0f} | {ready} | {error} |")
lines+=['','## Interpretation','',
        '- The largest dips occur during combined startup. Compare minimum voltage with pre-spin voltage, rather than using idle voltage as delivered shooting voltage.',
        '- Candidate cold-start Pollen first entered the target-speed band at1.705s; full selected-lane aim/speed acquisition occurred at3.173s. First entry is not a sustained-speed guarantee.',
        '- Large-angle readiness remains separate from wheel speed: an eight-second hold can finish while turret correction is still moving. Do not score that final transient as a settled calibration error.',
        '- No recent test reproduced the cable-dependent wheel stall after slack adjustment, despite startup supply dips. This does not establish a universal voltage model.',
        '- Pearson coefficients in the CSV/JSON are descriptive, per test/pose, using samples after5s; omit where voltage variation is below0.02V or speed variation is negligible. Quantized RPM, autocorrelated samples, changing commands/gains, current and warm-up limit interpretation. Samples are not independent volleys.',
        '- Do not pool startup and steady operation into a causal voltage fit. An RPM rise itself changes current and voltage. Different profiles and battery discharge confound cross-run comparisons.',
        '- Next voltage validation: repeat matched settings/poses under multiple measured battery conditions, including real balls. Log actual release voltage, recovery dips and observed outcomes. Keep RPM regulation/feed readiness; do not apply an arbitrary inverse-voltage multiplier to requested RPM.',
        '', '[Plot](voltage-rpm-comparison.png) | [CSV](voltage-test-summary.csv) | [JSON](voltage-test-summary.json)']
(BASE/'VOLTAGE-REPORT.md').write_text('\n'.join(lines)+'\n',encoding='utf-8')
print(json.dumps(run_records,indent=2))
print('Wrote voltage report, per-step CSV/JSON and PNG/PDF plots.')
