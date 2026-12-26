"""从原记录复算四组，并与候选修复副本对照，保留第 3 轮独立验证。"""
from pathlib import Path
import csv,sys,math
from collections import Counter
import numpy as np
here=Path(__file__).resolve().parent
sys.path.insert(0,str(here.parents[1]/'tools/gas_spring'))
import sample as s

def export(name,rows):
    with (here/name).open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,list(rows[0]))
        w.writeheader()
        w.writerows(rows)
def model(ft,x):
    return ft['a0']+x*(ft['a1']+x*ft['a2'])
def leg(x):
    return np.sqrt(.21**2+.25**2-2*.21*.25*np.cos(x))*1000
def prepare(path):
    rows=s.unpack(path)
    comp, pairs=s.paired(rows)
    summary, fits=s.summarize(pairs)
    assert len(comp)==4 and len(fits)==4
    print(path.name,len(rows),sum(r[2] for r in rows),sum(bool(r[2]) for r in rows),Counter(f.fault for _,f,_,_ in rows),len(pairs),Counter(r['reason'] for r in pairs))
    return rows,pairs,summary,fits

raw,pairs,summary,fits=prepare(here.parent/'capture.bin')
rest,rpairs,rsummary,rfits=prepare(here/'sensitivity_only.bin')
assert all(f==rest[f.seq][1] for _,f,*_ in raw)
assert all(f.seq==i for i,(_,f,*_) in enumerate(rest))
assert all(0<=b[1].ms-a[1].ms<=10 for a,b in zip(rest,rest[1:]))
assert all(f.group in range(4) and f.stage in range(12) and all(math.isfinite(x) for x in f[11:]) for _,f,*_ in rest)
with (here.parent/'趋势拟合.csv').open(encoding='utf-8-sig') as file:
    for old,new in zip(csv.DictReader(file),fits):
        for key in ('a0','a1','a2','MAE_N','baseline_MAE_N'):
            assert abs(float(old[key])-new[key])<1e-5
data=[];metrics=[];compare=[];pred=[]
for g,fit in enumerate(fits):
    name=s.GROUPS[g]
    repaired=rfits[g]
    rr=[f for _,f,*_ in raw if f.group==g]
    rs=[f for _,f,*_ in rest if f.group==g]
    sweep=lambda f:f.stage in [4,5]
    ok=[r for r in pairs if r['group']==g and not r['reason']]
    ok2=[r for r in rpairs if r['group']==g and not r['reason']]
    n=Counter(r['mm'] for r in ok)
    used=[r for r in ok if n[r['mm']]==3]
    test=[r for r in used if r['cycle']==3]
    x=np.array([r['beta_rad'] for r in test])
    y=np.array([r['Fc_N'] for r in test])
    k=np.array([r['K'] for r in test])
    err=model(fit,x)-y
    lo,hi=fit['min_rad'],fit['max_rad']
    xx=np.linspace(max(lo,repaired['min_rad']),min(hi,repaired['max_rad']),5001)
    d=np.abs(model(fit,xx)-model(repaired,xx))
    kx=np.array([s.ratio(u)[0] for u in xx])
    ind=lambda p:{(r["cycle"],r["mm"]):r for r in p}
    a,b=ind(ok),ind(ok2)
    dd=np.array([abs(a[key]['Fc_N']-b[key]['Fc_N']) for key in a.keys()&b.keys()])
    comp=dict(group=name,expected=len(rs),valid=len(rr),lost=len(rs)-len(rr),lost_percent=100*(1-len(rr)/len(rs)),lost_in_sweep=sum(map(sweep,rs))-sum(map(sweep,rr)),raw_pairs=len(ok),restored_pairs=len(ok2),added_pairs=len(b.keys()-a.keys()),removed_pairs=len(a.keys()-b.keys()),max_pair_delta_Fc_N=max(dd),max_fit_delta_Fc_N=max(d),max_fit_delta_FL_N=max(d*kx),raw_FL_MAE_N=fit['MAE_N'],restored_FL_MAE_N=repaired['MAE_N'])
    compare.append(comp)
    met=dict(group=name,degree=fit['degree'],a0=fit['a0'],a1=fit['a1'],a2=fit['a2'],min_rad=lo,max_rad=hi,min_mm=leg(lo),max_mm=leg(hi),min_Lc_mm=1000*s.ratio(lo)[1],max_Lc_mm=1000*s.ratio(hi)[1],Fc_short_N=model(fit,lo),Fc_long_N=model(fit,hi),train_points=2*len(test),validation_points=len(test),Fc_MAE_N=np.mean(abs(err)),Fc_RMSE_N=np.sqrt(np.mean(err**2)),Fc_R2=1-np.sum(err**2)/np.sum((y-np.mean(y))**2),FL_MAE_N=np.mean(abs(k*err)),FL_350_MAE_N=np.mean(abs(k*(350-y))),FL_improvement_pct=100*(1-np.mean(abs(k*err))/np.mean(abs(k*(350-y)))),FL_max_abs_error_N=np.max(abs(k*err)))
    metrics.append(met)
    print(comp);print(met)
    print('dropped/add',a.keys()-b.keys(), b.keys()-a.keys(),'reasons',Counter(r['reason'] for r in pairs if r['group']==g))
    for r in test:
        pred.append(dict(group=name,mm=r['mm'],beta_rad=r['beta_rad'],Fc_N=r['Fc_N'],pred_Fc_N=model(fit,r['beta_rad']),FL_N=r['FL_N'],pred_FL_N=r['K']*model(fit,r['beta_rad']),FL_350_N=r['theory_N']))
    for u in np.linspace(lo,hi,201):
        kk,lc=s.ratio(u)
        data.append(dict(group=name,beta_rad=u,length_mm=leg(u),Lc_mm=1000*lc,Fc_N=model(fit,u),FL_N=kk*model(fit,u),Fc_recovered_N=model(repaired,u) if repaired['min_rad']<=u<=repaired['max_rad'] else None))
export('丢帧影响.csv',compare);export('模型及验证.csv',metrics);export('第三轮验证.csv',pred);export('拟合曲线.csv',data)
for l in (.19,.2,.25,.30,.31):
    t=math.acos((.21**2+.25**2-l*l)/(.42*.25))
    print(l,t,[round(model(ft,t),2) for ft in fits])
