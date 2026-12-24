"""Render stationary BIOBUZZ TeleOp speeds. Optional argument: tape correction in inches."""
from pathlib import Path
import sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import colors, patches
from matplotlib.font_manager import FontProperties
from matplotlib.lines import Line2D

out=Path(__file__).resolve().parents[1]
offset=float(sys.argv[1]) if len(sys.argv)>1 else 0
ink='#142c40'; muted='#405970'; bg='#f8f9f6'; red='#ba2144'; blue='#1556bd'
dark='#334859'; grey='#aebfc9'
def font(b=False):return FontProperties(fname='C:/Windows/Fonts/segoeui'+('b' if b else '')+'.ttf')
fig=plt.figure(figsize=(16,11.6),facecolor=bg)
def label(x,y,t,size=12,b=False,c=ink,ha='left'):
 fig.text(x,y,t,fontproperties=font(b),fontsize=size,color=c,ha=ha,va='center')
label(.065,.957,'BIOBUZZ   /   23382                                      TELEOP     •     STATIONARY ROBOT',12,True,muted)
label(.065,.905,'Flywheel speed by field position',29,True)
label(.065,.859,'Robot center at 180° heading    •    Stationary    •    Default shot table    •    24-inch grid',13)
palette=['#c2e9ed','#48c1b0','#b2d775','#f9d363','#f49b53','#e96846','#9b3e65']
edges=[1410,1460,1480,1550.0001,1600,1710,1790,1800]
cmap=colors.ListedColormap(palette)
norm=colors.BoundaryNorm(edges,cmap.N)
z=np.linspace(0,144,1153)
x,y=np.meshgrid(z,z)
points=[('R1',57.5,53,red),('R2',57.5,91,red),('B1',84.5,53,blue),('B2',84.5,91,blue)]
for i,(team,tc) in enumerate([('Red',red),('Blue',blue)]):
 left=.068+i*.463
 ax=fig.add_axes([left,.298,.36,.36*16/11.6])
 mid=left+.18
 label(left,.818,team+' alliance',16,True,tc)
 label(left+.36,.818,'SCORING TABLE',10,True,muted,'right')
 map_x=144-x if i==0 else x
 px0=map_x+28.05801/25.4; py0=y+.175/25.4
 along=np.abs(py0-np.where(y<=72,53,91))
 d=np.hypot(px0-84.5,along)+offset
 corner=(np.abs(x-72)>=24)&(np.abs(y-72)>=24)
 wall_distance=144-px0
 preset=np.where(corner,np.where((wall_distance>=0)&(wall_distance<=48)&((py0<=48)|(py0>=96)),1520,1570),1420)
 speed=np.where(d<47,preset,np.interp(d,[48,60,70,80,83],[1460,1480,1600,1630+1600/13,1790]))
 boost=np.clip((24-wall_distance)/12,0,1)*np.clip((20-along)/12,0,1)*np.maximum(0,1520-speed)
 speed+=boost
 h=y-124
 speed-=20*np.clip(np.minimum(map_x-24+.1*h,24+1.05*h-map_x)/3,0,1)
 outward=map_x-96
 toward_end=np.abs(y-72)-24
 inner=(outward>=0)&(toward_end>=0)&(outward**2+toward_end**2<=24**2)
 speed[inner]=1470
 boost[inner]=0
 if i==0: red_speed=speed.copy()
 else: assert np.array_equal(speed,red_speed[:,::-1])
 ax.contour(x,y,boost,levels=[0.1],colors=[tc],linewidths=1.7,zorder=5)
 wall_x=10 if i==0 else 134
 assert all(speed[py*8,wall_x*8]==1520 for py in (53,91))
 ax.imshow(speed,origin='lower',extent=[0,144,0,144],cmap=cmap,norm=norm,interpolation='nearest')
 for j in range(24,144,24):
  ax.axvline(j,lw=.8,c=ink,alpha=.23)
  ax.axhline(j,lw=.8,c=ink,alpha=.23)
 ax.axhline(72,lw=1.1,c=ink,alpha=.55)
 ax.contour(x,y,(speed>1550).astype(float),levels=[.5],colors=[ink],linewidths=1.7,linestyles='dashed',zorder=4)
 ax.contour(x,y,d,levels=[47,60,70,80,83],colors='white',linewidths=.8,alpha=.8)
 for name,px,py,col in points:
  active=col==tc
  ax.scatter(px,py,s=560 if active else 440,edgecolors='white' if active else col,facecolors=col if active else bg,lw=2,zorder=5)
  ax.text(px,py,name,color='white' if active else col,fontproperties=font(True),ha='center',va='center',fontsize=11,zorder=6)
 for py in (38,106):
  px=38 if i==0 else 106
  assert speed[py*8,px*8]==1470
  ax.text(px,py,'1,470',ha='center',va='center',fontproperties=font(True),fontsize=11,color=ink)
 ax.set(xticks=range(0,145,24),yticks=range(0,145,24),xlim=(0,144),ylim=(0,144))
 ax.tick_params(length=0,labelsize=10,pad=5,colors=muted)
 ax.set_ylabel('Y  (in)',fontsize=11,color=muted)
 for spine in ax.spines.values():spine.set_color(ink);spine.set_linewidth(1.3)
 label(left,.256,'AUDIENCE',10,True,muted)
 label(mid,.256,'X  (in)',11,False,muted,'center')
 label(left,.223,('Aim points     R1  (57.5, 53)      R2  (57.5, 91)' if not i else 'Aim points     B1  (84.5, 53)      B2  (84.5, 91)'),12,True,tc)
label(.065,.178,'FLYWHEEL   /   TICKS PER SECOND',11,True)
fig.add_artist(Line2D([.479,.515],[.178,.178],ls='--',lw=2,c=ink,transform=fig.transFigure))
label(.523,.178,'Rapid ≤ 1,550     /     Precision > 1,550',12,True)
for j,(c,t) in enumerate(zip(palette,['1,420–1,459','1,460–1,479','1,480–1,550','1,551–1,599','1,600–1,709','1,710–1,789','1,790'])):
 l=.065+j*.119
 fig.add_artist(patches.Rectangle((l,.145),.117,.015,fc=c,transform=fig.transFigure))
 label(l+.0585,.127,t,11,True,ink,'center')
(out/'build').mkdir(exist_ok=True)
fig.savefig(out/'build/current-field-shading.png',dpi=180,bbox_inches='tight',pad_inches=.32)
fig.savefig(out/'build/current-field-preview.png',dpi=60,bbox_inches='tight',pad_inches=.32)
