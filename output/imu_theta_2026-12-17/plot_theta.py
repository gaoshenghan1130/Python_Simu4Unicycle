import csv, io
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

source = Path('/Users/gaoshenghan/Library/CloudStorage/GoogleDrive-shenghan@umich.edu/我的云端硬盘/Unicycle_Umich/Experiements/Experiment-2026 12 17/imu_theta_accuracy_2026-12-17.csv')
out = Path(__file__).resolve().parent
raw = source.read_text(encoding='utf-8-sig')
(out / 'original_measurements.csv').write_text(raw, encoding='utf-8-sig')
rows = list(csv.reader(io.StringIO(raw)))
batch = 1
records = []
for row in rows[1:]:
    if row and 'RESTART' in row[0]:
        batch += 1
        continue
    if len(row) < 2 or not row[1].strip():
        continue
    records.append((batch, float(row[0]), float(row[1])))
a = np.array(records)
assert len(a)==27
zeros = {int(b): a[(a[:,0]==b)&(a[:,1]==0),2].mean() for b in np.unique(a[:,0])}
with (out/'theta_cleaned.csv').open('w',encoding='utf-8-sig',newline='') as f:
    w=csv.writer(f)
    w.writerow(['Power_On_Batch','Reference_Theta_deg','IMU_Theta_deg','Sign_Reversed_IMU_deg','Batch_Zero_IMU_deg','Zero_Corrected_Theta_deg','Corrected_Error_deg'])
    for b,x,y in a:
        corrected=zeros[int(b)]-y
        w.writerow([int(b),x,y,-y,zeros[int(b)],corrected,corrected-x])
plt.rcParams.update({'font.size':11,'axes.spines.top':False,'axes.spines.right':False})
fig, axes=plt.subplots(1,3,figsize=(15,4.8),layout='constrained')
colors=['#2675b8','#e98b25','#249c81']
with (out/'theta_summary.csv').open('w',newline='') as f:
    w=csv.writer(f)
    w.writerow(['Power_On_Batch','Reference_Theta_deg','Count','Mean_IMU_deg','Sample_SD_IMU_deg','Mean_Zero_Corrected_Theta_deg','Mean_Corrected_Error_deg'])
    for b,c in zip(np.unique(a[:,0]),colors):
        means=[]; sds=[]; corr=[]
        for x in [0,5,10]:
            ys=a[(a[:,0]==b)&(a[:,1]==x),2]
            means.append(ys.mean()); sds.append(ys.std(ddof=1)); corr.append(zeros[int(b)]-ys.mean())
            w.writerow([int(b),x,len(ys),ys.mean(),ys.std(ddof=1),corr[-1],corr[-1]-x])
            axes[0].scatter(np.full(len(ys),x)+(b-2)*0.12,ys,color=c,alpha=.4,s=24)
        label=f'Batch {int(b)}'
        axes[0].errorbar([0,5,10],means,yerr=sds,color=c,marker='o',capsize=4,label=label)
        axes[1].errorbar([0,5,10],corr,yerr=sds,color=c,marker='o',capsize=4,label=label)
        axes[2].errorbar([0,5,10],np.array(corr)-[0,5,10],yerr=sds,color=c,marker='o',capsize=4,label=label)
axes[0].set(title='Raw IMU readings',ylabel='IMU theta (deg)')
axes[1].plot([0,10],[0,10],'k--',lw=1,label='Ideal')
axes[1].set(title='Sign + batch zero correction',ylabel='Corrected theta (deg)')
axes[2].axhline(0,color='black',ls='--',lw=1)
axes[2].set(title='Residual after correction',ylabel='Corrected theta - reference (deg)')
for ax in axes:
    ax.set_xlabel('Reference theta (deg)'); ax.set_xticks([0,5,10]); ax.grid(alpha=.2); ax.legend(fontsize=9)
fig.suptitle('IMU theta static test | 3 power-on batches, 3 readings per angle',fontsize=15)
fig.supxlabel('Points/lines: means; bars: sample SD. Correction = batch mean IMU at 0 deg - raw IMU. Zero data also define the correction.',fontsize=10)
fig.savefig(out/'theta_comparison.png',dpi=200)
fig.savefig(out/'theta_comparison.pdf')
print('Batch zero readings:', zeros)
print((out/'theta_summary.csv').read_text())
