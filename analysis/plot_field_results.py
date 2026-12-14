# Author: Eduardo S. Ferreira (ISEL), 2026
"""Field-campaign figures: TTFF histogram, uplink RSSI per gateway, battery voltage."""
import json, os, matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import matplotlib.dates as mdates
from datetime import datetime
import numpy as np
BLUE='#1F6FB4'; ORANGE='#D9770F'; INK='#222222'; MUTED='#6B6B6B'; GRID='#DDDDDD'
plt.rcParams.update({
 'font.family':'serif','font.serif':['TeX Gyre Pagella','Palatino Linotype','DejaVu Serif'],
 'font.size':7.5,'axes.labelsize':7.5,'legend.fontsize':7,'xtick.labelsize':7,'ytick.labelsize':7,
 'axes.edgecolor':'#888888','axes.linewidth':0.6,'xtick.color':MUTED,'ytick.color':MUTED,
 'axes.labelcolor':INK,'text.color':INK,'figure.dpi':300,'savefig.dpi':400,'savefig.bbox':'tight','savefig.pad_inches':0.02})
CM=1/2.54; W=11.5
HERE=os.path.dirname(os.path.abspath(__file__))
DATA=os.path.join(HERE,'..','data','field_campaign_2026-06.jsonl')
OUT=os.path.join(HERE,'..','results','figures')
os.makedirs(OUT,exist_ok=True)
rows=[json.loads(l) for l in open(DATA)]
for r in rows: r['t']=datetime.fromisoformat(r['ts'])
def clean(ax):
    ax.yaxis.grid(True,color=GRID,linewidth=0.5,zorder=0); ax.set_axisbelow(True)
    for sp in ('top','right'): ax.spines[sp].set_visible(False)
# TTFF
cold=[r['ttff_s'] for r in rows if r.get('gps_start')=='cold' and r.get('ttff_s') is not None]
hot=[r['ttff_s'] for r in rows if r.get('gps_start')=='hot' and r.get('ttff_s') is not None]
bins=np.arange(0,110,10)
fig,ax=plt.subplots(figsize=(W*CM,4.9*CM))
ax.hist([hot,cold],bins=bins,color=[BLUE,ORANGE],label=['Warm start (receiver kept powered), n = 36','Cold start (receiver previously off), n = 46'],rwidth=0.86,zorder=3)
ax.set_xlabel('Time to first fix (s)'); ax.set_ylabel('Number of fixes'); ax.set_xticks(bins); clean(ax)
ax.legend(frameon=False,loc='upper right')
ax.annotate('median 1 s',xy=(5,len(hot)-1),xytext=(16,len(hot)-3),fontsize=6.8,arrowprops=dict(arrowstyle='-',color=MUTED,lw=0.6))
ax.annotate('median 45 s',xy=(46,7),xytext=(58,12),fontsize=6.8,arrowprops=dict(arrowstyle='-',color=MUTED,lw=0.6))
fig.savefig(os.path.join(OUT,'ttff_histogram.png')); plt.close(fig)
# RSSI
own=[(r['t'],r['rssi_ul']) for r in rows if r['gateway']=='local-gw']
peer=[(r['t'],r['rssi_ul']) for r in rows if r['gateway']!='local-gw']
fig,ax=plt.subplots(figsize=(W*CM,4.9*CM))
ax.axhline(-132,color=MUTED,ls='--',lw=0.8,zorder=2)
ax.text(rows[-1]['t'],-130.5,'indicative SF10 sensitivity (−132 dBm)',fontsize=6.4,color=MUTED,va='bottom',ha='right')
ax.scatter([x[0] for x in own],[x[1] for x in own],s=12,marker='o',color=BLUE,label='Local gateway (SenseCAP M2)',zorder=3,linewidths=0)
ax.scatter([x[0] for x in peer],[x[1] for x in peer],s=14,marker='^',color=ORANGE,label='Community peering (Packet Broker)',zorder=3,linewidths=0)
ax.set_ylabel('Uplink RSSI (dBm)'); ax.set_ylim(-145,-18)
ax.xaxis.set_major_formatter(mdates.DateFormatter('%d %b')); ax.xaxis.set_major_locator(mdates.DayLocator(interval=2)); clean(ax)
ax.legend(frameon=False,loc='lower center',bbox_to_anchor=(0.5,1.0),ncol=2,handletextpad=0.4,columnspacing=1.4)
fig.savefig(os.path.join(OUT,'uplink_rssi.png')); plt.close(fig)
# battery
fig,ax=plt.subplots(figsize=(W*CM,4.4*CM))
ax.plot([r['t'] for r in rows],[r['battery_v'] for r in rows],color=BLUE,lw=1.1,zorder=3)
ax.set_ylabel('Battery voltage (V)'); ax.set_ylim(3.2,4.25)
ax.xaxis.set_major_formatter(mdates.DateFormatter('%d %b')); ax.xaxis.set_major_locator(mdates.DayLocator(interval=2)); clean(ax)
i=max(range(1,len(rows)),key=lambda k: rows[k]['battery_v']-rows[k-1]['battery_v'])
ax.annotate('recharge (24 June)',xy=(rows[i]['t'],rows[i]['battery_v']),xytext=(rows[i]['t'],4.17),fontsize=6.8,ha='center',arrowprops=dict(arrowstyle='->',color=MUTED,lw=0.6))
fig.savefig(os.path.join(OUT,'battery_voltage.png')); plt.close(fig)
print('plots ok')
