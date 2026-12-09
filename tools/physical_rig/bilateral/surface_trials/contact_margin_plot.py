"""Plot the frozen44/45 historical model comparison, not a hardware result."""
from pathlib import Path
import json
import sys

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

from measure import ref


def plot(workspace,output,receipt):
    workspace,output,receipt=map(Path,(workspace,output,receipt))
    groups=[('Previous event',workspace/'session44-moving-contact-model001/SCORED002.json'),
        ('Motion margin',workspace/'session45-moving-contact-margin-model001/SCORED001.json'),
        ('Margin +1 ms dispatch',workspace/'session45-contact-dispatch-delay001/delay1/SCORED001.json'),
        ('Margin +2 ms dispatch',workspace/'session45-contact-dispatch-delay001/delay2/SCORED001.json')]
    rows=[json.loads(p.read_text())['rows'] for _,p in groups]
    assert all([r['case'] for r in rs]==[r['case'] for r in rows[0]] for rs in rows)
    labels=[]
    for r in rows[0]:
        parts=r['case'].split('-');labels.append(parts[3]+' '+parts[4]+'\nwall '+parts[5].replace('upper',''))
    fig,ax=plt.subplots(figsize=(12,4.8),layout='constrained');x=np.arange(8)
    for i,((label,_),rs,color) in enumerate(zip(groups,rows,['#a7a9ac','#277da8','#43aa8b','#f9c74f'])):
        ax.bar(x+(i-1.5)*.19,[r['windows']['firstzero']['values_mrad'][-1] for r in rs],.18,label=label,color=color)
    ax.axhline(3,color='#c0392b',linestyle='--',label='Unchanged 3 mrad gate',linewidth=1)
    ax.set_xticks(x,labels);ax.set_ylim(0,4.15)
    ax.set_ylabel('Relative detrended peak-to-peak (mrad)')
    ax.set_title('First 5 s from actual neutral application: historical K500 lower-face models')
    ax.legend(ncol=3,fontsize=9,loc='upper left');ax.grid(axis='y',alpha=.15)
    fig.text(.5,-.06,'All three margin groups pass all six original gates (24/24). Historical geometry; no hardware qualification.',ha='center',fontsize=9)
    files=[]
    for suffix in ('.png','.svg'):
        p=output.with_suffix(suffix);assert not p.exists();fig.savefig(p,dpi=160,bbox_inches='tight');files.append(ref(p))
    with receipt.open('x') as f:json.dump(dict(script=ref(__file__),data=[ref(p) for _,p in groups],outputs=files),f,indent=2)


if __name__=='__main__':plot(*sys.argv[1:])
