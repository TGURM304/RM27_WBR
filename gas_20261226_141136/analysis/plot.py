"""左右腿模型、接地对照和独立验证点。"""
import csv
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib import font_manager
base=Path(__file__).resolve().parent
def read(name):
    with (base/name).open(encoding='utf-8-sig') as f:
        return list(csv.DictReader(f))
metrics=read('模型及验证.csv')
points=read('第三轮验证.csv')
navy='#122e46'; muted='#456077'; gray='#738595'
fonts={f.name for f in font_manager.fontManager.ttflist}
font=next(f for f in ['Noto Sans CJK SC','Noto Sans CJK JP','Noto Serif CJK SC','Microsoft YaHei'] if f in fonts)
plt.rcParams.update({'font.family':font,'text.color':navy,'axes.labelcolor':muted,'axes.unicode_minus':False,'xtick.color':muted,'ytick.color':muted,'font.size':11})
fig,axes=plt.subplots(1,2,figsize=(14,7.25),dpi=155)
fig.subplots_adjust(left=.078,right=.975,top=.748,bottom=.238,wspace=.165)
fig.text(.038,.926,'膝关节夹角与气弹簧等效推力',fontsize=21,weight='bold')
fig.text(.966,.93,'RM27 WBR    /    2026.12.26',fontsize=12,ha='right',color=muted)
fig.text(.04,.86,'实线为固定摆角组的拟合曲线，圆点为第 3 轮独立验证值。灰色虚线为自由接地组拟合，水平点线为原 350 N 模型。',fontsize=12.2,color=muted)
for i,(ax,side,col) in enumerate(zip(axes,['左腿','右腿'],['#007C78','#C55A20'])):
    m=metrics[2*i+1]
    a,b=metrics[2*i]['group'][0],m['group'][0]
    ax.set_title(f'{side}    /    {b} 固定摆角    ·    {a} 接地对照',color=col,fontsize=14,loc='left',pad=11,weight='bold')
    for j in range(2):
        r=metrics[2*i+j]; x=np.linspace(float(r['min_rad']),float(r['max_rad']),300)
        y=np.polynomial.polynomial.polyval(x,[float(r['a'+str(k)]) for k in range(3)])
        ax.plot(x,y,c=col if j else gray,ls='-' if j else '--',lw=2.6 if j else 1.9)
    ps=[r for r in points if r['group']==m['group']]
    ax.scatter([float(p['beta_rad']) for p in ps],[float(p['Fc_N']) for p in ps],s=31,facecolor='white',edgecolor=col,lw=1.35,zorder=4)
    ax.set(xlim=(.78,1.56),ylim=(336,553),xticks=np.arange(.8,1.51,.1),yticks=np.arange(350,551,50),xlabel='膝内角 β  (rad)')
    if not i:ax.set_ylabel('气弹簧等效推力 Fc  (N)',labelpad=10)
    ax.axhline(350,ls=':',lw=1.8,c='#838D9B')
    ax.spines[['top','right']].set_visible(False)
    ax.spines[['bottom','left']].set_color('#BCD1D9')
    ax.grid(axis='y',lw=.8,c='#E3EBEF');ax.set_axisbelow(True)
    ax.tick_params(length=0,pad=7)
    label='Fc = %.2f − %.2f β + %.2f β²'%(float(m['a0']),-float(m['a1']),float(m['a2']))
    ax.text(.01,-.285,label,color=col,fontsize=14,weight='bold',transform=ax.transAxes)
    ax.text(.01,-.391,'验证 MAE    Fc %.2f N     /     腿推力 %.2f N     ·     %d 个位置'%(float(m['Fc_MAE_N']),float(m['FL_MAE_N']),int(m['validation_points'])),fontsize=11.7,color=muted,transform=ax.transAxes)
fig.savefig(base/'左右腿推力拟合.png',facecolor='white')
