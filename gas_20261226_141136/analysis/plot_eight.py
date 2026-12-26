"""用原始有效伸收配对和已验证的各组模型绘制八张对照图。"""
from pathlib import Path
import csv
import sys
import zipfile

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.lines import Line2D

base = Path(__file__).resolve().parent
dest = base / "推力散点与拟合"
dest.mkdir(exist_ok=True)
sys.path.insert(0, str(base.parent.parent / "tools/gas_spring"))
from sample import ratio


def read(path):
    with (base / path).open(encoding="utf-8-sig", newline="") as f:
        return list(csv.DictReader(f))


pairs = [r for r in read("../伸收配对.csv") if not r["reason"]]
models = sorted(read("../趋势拟合.csv"), key=lambda r: int(r["group"]))
ref = read("拟合曲线.csv")
groups = []
for i, m in enumerate(models):
    rows = [r for r in pairs if (r["boot"],r["group"],r["attempt"]) ==
            (m["boot"],m["group"],m["attempt"])]
    beta, length, fl, fc_out, k_out = np.array([[float(r[key]) for key in
        ("beta_rad","length_m","FL_N","Fc_N","K")] for r in rows]).T
    # Fx 是无量纲传动系数，采用与采集程序相同的机构几何。
    fx = np.array([ratio(b)[0] for b in beta])
    assert (fx > 0).all()
    fc = fl / fx
    np.testing.assert_allclose(fx, k_out, rtol=1e-10)
    np.testing.assert_allclose(fc, fc_out, rtol=1e-10)
    # 一条 Fc(β) 模型映射到四组坐标，曲线只覆盖原拟合区间。
    b = np.linspace(float(m["min_rad"]),float(m["max_rad"]),601)
    l = 1000*np.sqrt(.21**2+.25**2-2*.21*.25*np.cos(b))
    c = float(m["a0"])+b*(float(m["a1"])+b*float(m["a2"]))
    f = c * np.array([ratio(x)[0] for x in b])
    curve = np.array([l, b, f, c])
    check = np.array([[float(r[key]) for key in ("length_mm","beta_rad","FL_N","Fc_N")]
                      for r in ref if r["group"].startswith("ABCD"[i])])
    np.testing.assert_allclose(curve[:,::3].T,check,rtol=1e-9)
    groups.append((np.array([1000*length,beta,fl,fc]),curve))
    print("ABCD"[i],len(rows), "pairs", "FL endpoints", f[0],f[-1], "Fc",c[0],c[-1])
assert len(pairs) == sum(p.shape[1] for p,_ in groups) == 316

ink="#122E45"
muted="#435D71"
colors=["#C65A1B","#007975"]
faces=["#FFE7D4","#BEEAE6"]
marks=["o","^"]
fonts={f.name for f in font_manager.fontManager.ttflist}
font=next(f for f in ['Noto Sans CJK SC','Noto Sans CJK JP','Noto Serif CJK SC','Microsoft YaHei'] if f in fonts)
plt.rcParams.update({"font.family":font,"font.size":11,"text.color":ink,"axes.labelcolor":ink,
                     "xtick.color":muted,"ytick.color":muted,"axes.unicode_minus":False,
                     "mathtext.fontset":"dejavusans","axes.axisbelow":True})
names=["虚拟腿长","膝关节夹角","虚拟腿等效推力","气弹簧轴向推力"]
labels=[r"虚拟腿长  $L_0$  (mm)",r"膝关节夹角  $\beta$  (rad)",
        r"虚拟腿等效推力  $F_L$  (N)",r"反算气弹簧推力  $F_c$  (N)"]
limits=[(178,322),(.785,1.555),(85,126),(375,550)]
ticks=[np.arange(180,321,20),np.arange(.8,1.551,.1),np.arange(85,126,5),np.arange(380,541,20)]
views=[(0,2),(1,2),(0,3),(1,3)]
sides=["左腿","右腿"]


def draw(ax, side, x, y, small=False):
    handles=[]
    for j in range(2):
        idx=2*side+j
        pts, fit=groups[idx]
        color=colors[j]
        size=(5.6 if small else 8.0)+j*.7
        style=(0,(4,2)) if j==0 else "-"
        ax.scatter(pts[x],pts[y],s=size**2,marker=marks[j],facecolors=faces[j],
                   edgecolors=color,linewidths=.95 if small else 1.3,alpha=.82,zorder=3)
        ax.plot(fit[x],fit[y],color=color,ls=style,lw=1.65 if small else 2.2,zorder=4)
        condition=["自由接地","固定摆角"][j]
        handles.append(Line2D([],[],color=color,ls=style,marker=marks[j],mfc=faces[j],
                              ms=size,mew=1.2,lw=1.9,label=f'{"ABCD"[idx]}  {condition}  ({pts.shape[1]})'))
    ax.grid(True,color="#DFE7EC",lw=.75)
    ax.spines[["top","right"]].set_visible(False)
    for edge in ["left","bottom"]:
        ax.spines[edge].set_color("#91A6B2")
    ax.set_xticks(ticks[x])
    ax.set_yticks(ticks[y] if not small or y==2 else ticks[y][::2])
    ax.set_xlim(limits[x])
    ax.set_ylim(limits[y])
    ax.set_xlabel(labels[x],fontsize=10.5 if small else 14,labelpad=6)
    ax.set_ylabel(labels[y],fontsize=10.5 if small else 14,labelpad=7)
    ax.tick_params(length=0,pad=5,labelsize=9.5 if small else 12)
    ax.legend(handles=handles,loc="lower right" if y==2 else "upper right",ncol=1,
              frameon=True,facecolor="white",edgecolor="none",framealpha=.94,
              handlelength=2.9,borderpad=.7,fontsize=9.6 if small else 12.4)
    ax.set_title(f"{sides[side]}   /   {names[x]}与{names[y]}",loc="left",
                 fontsize=14 if small else 20,weight="bold",pad=11 if small else 18)


files=[]
for row,(x,y) in enumerate(views):
    for side in (0,1):
        fig,ax=plt.subplots(figsize=(11,6.8))
        fig.subplots_adjust(left=.111,right=.967,top=.85,bottom=.19)
        draw(ax,side,x,y)
        formula = r"$F_L=F_x(\beta)\,F_c(\beta)$" if y==2 else r"$F_c=F_L\,/\,F_x(\beta)$"
        fig.text(.965,.90,formula,ha="right",fontsize=15,color=muted)
        fig.text(.111,.038,"散点为三轮有效伸收配对，括号内为点数。曲线采用前两轮拟合结果，仅绘制拟合区间。",color=muted,fontsize=11)
        fig.text(.967,.038,"RM27 WBR    /    2026.12.26",ha="right",fontsize=10,color=muted)
        file=dest/f"{2*row+side+1:02d}_{sides[side]}_{names[x]}_{'FL' if y==2 else 'Fc'}.png"
        fig.savefig(file,dpi=220)
        plt.close(fig)
        files.append(file)

fig,axes=plt.subplots(4,2,figsize=(14.4,18.8))
fig.subplots_adjust(left=.066,right=.98,top=.914,bottom=.056,wspace=.19,hspace=.49)
fig.text(.066,.962,"左右腿气弹簧推力   /   实测散点与拟合曲线",fontsize=23,weight="bold")
fig.text(.979,.964,"RM27 WBR    /    2026.12.26",fontsize=12,color=muted,ha="right")
fig.text(.066,.939,r"散点为三轮有效伸收配对，括号内为点数。曲线仅覆盖前两轮的拟合区间。气弹簧轴向推力按  $F_c = F_L / F_x(\beta)$  反算。",color=muted,fontsize=12)
for row,(x,y) in enumerate(views):
    for side in (0,1):
        draw(axes[row,side],side,x,y,True)
fig.savefig(dest/"总览.png",dpi=120)
plt.close(fig)
with zipfile.ZipFile(dest/"左右腿推力八图.zip","w",compression=zipfile.ZIP_DEFLATED) as archive:
    for file in files:
        archive.write(file, file.name)
with zipfile.ZipFile(dest/"左右腿推力八图.zip") as archive:
    assert len(archive.namelist())==8 and archive.testzip() is None
