"""Slide charts for the passer-by contact runs (RPP vs MPPI) from extract_for_charts JSON.

Usage: python3 scripts/sim/plot_walker_contact.py <extract.json> ros2_ws/src/hospital_sim/maps/hospital_lobby.pgm <out_dir> [source_label]
source_label (default contact_poses_walkfix_20261202) names the raw pose folder in the chart footer.
Discomfort time sums every passerby_* key of a run (2 walkers, or 4 with hospital_lobby_crowd_layout.yaml).
Writes walkfix_fig1..4 PNGs (min gap per run, gap vs time, corridor trajectories, time within 20 cm).
"""
import sys, json, os
import numpy as np
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
from matplotlib.patches import Circle
fonts=[f.name for f in fm.fontManager.ttflist]
for cand in ("NanumGothic","Noto Sans CJK KR","Noto Sans KR","Noto Sans CJK JP","UnDotum","Baekmuk Gulim"):  # CJK .ttc registers as JP but has Hangul
    if cand in fonts: plt.rcParams["font.family"]=cand; break
else: print("WARNING: no Korean font found", sorted(set(f for f in fonts if "CJK" in f or "Nanum" in f)))
plt.rcParams.update({"axes.unicode_minus":False,"font.size":13,"axes.edgecolor":"#9c9c9c","axes.labelcolor":"#3a3a3a",
 "xtick.color":"#5a5a5a","ytick.color":"#5a5a5a","axes.spines.top":False,"axes.spines.right":False,"axes.grid":True,
 "grid.color":"#e6e6e6","grid.linewidth":0.8,"figure.facecolor":"white","axes.facecolor":"white","savefig.dpi":200})
RPP="#257de0"; MPPI="#f47230"; INK="#2b2b2b"; MUTED="#7a7a7a"
ext_path,pgm,out=sys.argv[1:4]; label=sys.argv[4] if len(sys.argv)>4 else "contact_poses_walkfix_20261202"; os.makedirs(out,exist_ok=True)
d=json.load(open(ext_path))
runs={"rpp":[],"mppi":[]}
for k in sorted(d): runs[d[k]["ctl"]].append((k,d[k]))
names=lambda c:"~".join([runs[c][0][0][-6:],runs[c][-1][0][-6:]])
SRC=f"출처: Gazebo 실제 자세 기록 results/{label} (행인 약국 출발 시 시작, RPP {names('rpp')}, MPPI {names('mppi')})"
CTLS=[("rpp",RPP,"RPP"),("mppi",MPPI,"MPPI")]
def walkers(v): return sorted(k for k in v if k.startswith("passerby_"))
def near(v): return sum(v[w]["s_gap_lt0.2"] for w in walkers(v))
def nover(c): return sum(1 for _,v in runs[c] if v["passerby_1"]["s_gap_le0"]>0.2)
# fig1
fig,ax=plt.subplots(figsize=(8,5.6))
ax.axhspan(-20,0,color="#f1f1f1",zorder=0); ax.axhline(0,color=INK,lw=1.2,zorder=1)
for xi,(c,col,name) in enumerate(CTLS):
    pts=sorted(((v["passerby_1"]["gap_min"]*100,i+1) for i,(k,v) in enumerate(runs[c])))
    groups=[]
    for g,r in pts:
        ax.scatter(xi,g,s=110,color=col,edgecolor="white",linewidth=2,zorder=3)
        if groups and g-groups[-1][-1][0]<1.6: groups[-1].append((g,r))
        else: groups.append([(g,r)])
    for grp in groups:
        y=sum(a for a,_ in grp)/len(grp)
        ax.annotate(", ".join(f"{r}회 {a:+.1f}" for a,r in grp),(xi,y),xytext=(14,-4),textcoords="offset points",fontsize=10,color=INK)
ax.set_xticks([0,1]); ax.set_xticklabels([f"{n}\n겹침 {nover(c)}/{len(runs[c])}" for c,_,n in CTLS])
ax.set_xlim(-0.5,1.6); ax.set_ylim(-16,max(12,max(v['passerby_1']['gap_min']*100 for c in runs for _,v in runs[c])+5))
ax.text(1.55,-14.5,"0 아래 = 로봇·행인 충돌 형상이 겹침",ha="right",color=MUTED,fontsize=11)
ax.set_ylabel("passerby_1 최소 틈 (cm)")
ax.set_title("같은 지점에서 마주쳤을 때 행인과의 최소 틈 (각 5회)",loc="left",fontsize=15,color=INK,pad=12)
fig.text(0.01,0.01,"틈 = 로봇 원(r 0.20 m)-행인 충돌 박스 거리, 약 20 Hz. "+SRC,fontsize=8,color=MUTED,wrap=True)
fig.tight_layout(rect=(0,0.07,1,1)); fig.savefig(os.path.join(out,"walkfix_fig1_min_gap.png")); plt.close(fig)
# fig2
fig,axs=plt.subplots(1,2,figsize=(12,5.2),sharey=True)
for ax,(c,col,title) in zip(axs,CTLS):
    ax.axhspan(-20,0,color="#f1f1f1",zorder=0); ax.axhline(0,color=INK,lw=1.1); ax.axhline(20,color=MUTED,lw=1,ls=(0,(4,3)))
    for i,(k,v) in enumerate(runs[c]):
        t=[p[0] for p in v["gap_series"]]; g=[p[1] for p in v["gap_series"]]
        bad=v["passerby_1"]["s_gap_le0"]>0.2
        ax.plot(t,g,color=col,lw=2.0 if bad else 1.3,alpha=0.95 if bad else 0.5)
    ax.set_xlim(-15,15); ax.set_ylim(-20,120); ax.set_title(title,loc="left",fontsize=14,color=INK)
    ax.set_xlabel("가장 가까워진 순간 기준 시간 (s)")
axs[0].set_ylabel("passerby_1과의 틈 (cm)")
axs[1].text(14.5,22,"20 cm: CrowdNav 불편 거리",ha="right",fontsize=10,color=MUTED)
axs[1].text(14.5,-16,"0 아래 = 겹침",ha="right",fontsize=10,color=MUTED)
fig.suptitle("같은 지점에서 마주칠 때 틈의 변화 (각 5회, 굵은 선 = 겹침 발생)",x=0.01,ha="left",fontsize=15,color=INK)
fig.text(0.01,0.01,SRC,fontsize=9,color=MUTED)
fig.tight_layout(rect=(0,0.04,1,0.95)); fig.savefig(os.path.join(out,"walkfix_fig2_gap_time.png")); plt.close(fig)
# fig3
with open(pgm,"rb") as f:
    f.readline(); line=f.readline()
    while line.startswith(b"#"): line=f.readline()
    w,h=map(int,line.split()); f.readline(); img=np.frombuffer(f.read(),np.uint8).reshape(h,w)
res=0.05; ox,oy=-0.5,-0.5; extent=(ox,ox+w*res,oy,oy+h*res)
fig,axs=plt.subplots(1,2,figsize=(9,8.4),sharey=True)
for ax,(c,col,title) in zip(axs,CTLS):
    ax.imshow(np.flipud(img),cmap="gray",origin="lower",extent=extent,vmin=0,vmax=255,alpha=0.8); ax.grid(False)
    for i,(k,v) in enumerate(runs[c]):
        tr=np.array(v["traj"],float); tr[:,1:]/=100; tr=tr[(tr[:,0]>=-20)&(tr[:,0]<=20)]
        ax.plot(tr[:,1],tr[:,2],color=col,lw=1.6,alpha=0.85)
        j=np.argmin(abs(tr[:,0]))
        ax.add_patch(Circle((tr[j,1],tr[j,2]),0.20,fc=col,ec="white",lw=1.2,zorder=4))
        ax.scatter(tr[j,3],tr[j,4],marker="s",s=60,color="#4a4a4a",edgecolor="white",zorder=4)
    ax.plot([9,9],[7,16],color=MUTED,lw=1,ls=(0,(4,3)))
    ax.set_xlim(6.3,11.3); ax.set_ylim(6,19.2); ax.set_aspect("equal")
    ax.set_title(title,loc="left",fontsize=14,color=INK); ax.set_xlabel("x (m)")
axs[0].set_ylabel("y (m)"); axs[1].text(9.1,7.1,"행인 왕복 경로",fontsize=9,color=MUTED)
fig.suptitle("약국→대기실 복도 구간 로봇 궤적 (가장 가까워진 순간 ±20 s)\n원 = 그 순간의 로봇(r 0.2 m), 네모 = 그때의 행인",x=0.01,ha="left",fontsize=13,color=INK)
fig.text(0.01,0.01,SRC,fontsize=7,color=MUTED)
fig.tight_layout(rect=(0,0.03,1,0.93)); fig.savefig(os.path.join(out,"walkfix_fig3_trajectory.png")); plt.close(fig)
# fig4
fig,ax=plt.subplots(figsize=(8,5.2))
for xi,(c,col,_) in enumerate(CTLS):
    pts=sorted((near(v),i+1) for i,(k,v) in enumerate(runs[c]))
    groups=[]
    for s_,r in pts:
        ax.scatter(xi,s_,s=110,color=col,edgecolor="white",linewidth=2,zorder=3)
        if groups and s_-groups[-1][-1][0]<0.8: groups[-1].append((s_,r))
        else: groups.append([(s_,r)])
    for g in groups:
        y=sum(a for a,_ in g)/len(g)
        ax.annotate(", ".join(f"{r}회 {a:.1f}" for a,r in g)+" s",(xi,y),xytext=(14,-4),textcoords="offset points",fontsize=10,color=INK)
ax.set_xticks([0,1]); ax.set_xticklabels(["RPP","MPPI"]); ax.set_xlim(-0.5,1.7)
ax.set_ylabel("행인과 틈 20 cm 미만이었던 시간 (s)")
ax.set_title("불편 거리 안에 머문 시간, 회차별 (CrowdNav discomfort 기준)",loc="left",fontsize=14,color=INK,pad=12)
fig.text(0.01,0.01,"행인 "+str(len(walkers(runs['rpp'][0][1])))+"명 합계. "+SRC,fontsize=8,color=MUTED,wrap=True)
fig.tight_layout(rect=(0,0.06,1,1)); fig.savefig(os.path.join(out,"walkfix_fig4_discomfort_time.png")); plt.close(fig)
for c,_,n in CTLS:
    print(n,"overlap",nover(c),f"/{len(runs[c])} gap_min cm",[round(v['passerby_1']['gap_min']*100,1) for _,v in runs[c]],
          "s_lt0.2",[round(near(v),2) for _,v in runs[c]],
          "s_le0",[v['passerby_1']['s_gap_le0'] for _,v in runs[c]],"path_m",[v['path_len_m'] for _,v in runs[c]])
