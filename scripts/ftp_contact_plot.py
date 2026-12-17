"""Plot force, clearance, and hand/table interference from a recorded mission."""
import sys
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


def plot(run):
    data=np.load(run/'ftp_contacts.npz')
    samples=data['samples']
    time=samples[:,0]
    if (run/'ftp_clearance.npz').exists():
        start=np.load(run/'ftp_clearance.npz')['samples'][0,0]-.4
    else:
        start=0
    fig,axes=plt.subplots(4,1,figsize=(11,7.4),sharex=True,layout='constrained',
                          gridspec_kw={'height_ratios':[2,1,1,1]})
    for ax in axes:
        ax.spines[['top','right']].set_visible(False)
        ax.grid(axis='y',color='#dfe4e9',lw=.65)
        ax.set_axisbelow(True)
    for i,color in enumerate(['#7c3aed','#006694','#008873','#c45900','#cf2961']):
        axes[0].plot(time,samples[:,5+i],lw=1,label=data['fields'][5+i].capitalize(),color=color)
    axes[0].legend(ncols=5,frameon=False,loc='upper right')
    axes[0].set_yscale('symlog',linthresh=.1)
    axes[0].set_ylabel('Inward load (N)')
    axes[0].set_ylim(top=max(2.,samples[:,5:].max()*2.5))
    axes[1].plot(time,samples[:,2],lw=1.5,color='#008873',label='Left palm')
    axes[1].axhline(.981,ls='--',color='#697680',label='Half cup weight')
    axes[1].set_ylabel('Support (N)')
    axes[1].legend(ncols=2,frameon=False,loc='lower right')
    axes[2].plot(time,samples[:,1]*1000,color='#006694')
    axes[2].axhline(90,ls='--',color='#697680',label='90 mm diagnostic threshold')
    axes[2].set_ylabel('Base gap (mm)')
    axes[2].legend(frameon=False,loc='center right')
    axes[3].fill_between(time,0,samples[:,4]*1000,color='#cf2961')
    axes[3].set_ylabel('Robot / table\ndepth (mm)')
    axes[3].set_ylim(bottom=0)
    axes[3].set_xlim(max(0,start),time[-1])
    axes[3].set_xlabel('Simulation time (s)')
    fig.suptitle(f'G1   /   {run.name}    •    Newton contact measurements at 1 kHz',x=.01,ha='left',fontweight='bold')
    fig.savefig(run/'contact_timeline.png',dpi=160)
    plt.close(fig)


if __name__=='__main__':
    for path in sys.argv[1:]:
        plot(Path(path))
