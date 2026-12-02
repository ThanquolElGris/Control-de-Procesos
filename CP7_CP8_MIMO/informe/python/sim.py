import numpy as np, control as ct, matplotlib
matplotlib.use('Agg'); import matplotlib.pyplot as plt, json
plt.rcParams.update({'font.size':9,'font.family':'serif','axes.grid':True,'grid.alpha':.3,'lines.linewidth':1.3})
s=ct.tf('s')
def loop(P,C1,C2,D12=0,D21=0,kint=1.0):
    b=[]
    def blk(sys,i,o,n):
        sys=ct.tf(sys) if not isinstance(sys,ct.TransferFunction) else sys
        b.append(ct.tf2io(sys,inputs=i,outputs=o,name=n))
    blk(C1,'e1','v1','C1'); blk(C2,'e2','v2','C2')
    blk(ct.tf([D12],[1]),'v2','d12','D12'); blk(ct.tf([D21],[1]),'v1','d21','D21')
    blk(P[0][0],'u1','y11','P11'); blk(kint*P[0][1],'u2','y12','P12')
    blk(kint*P[1][0],'u1','y21','P21'); blk(P[1][1],'u2','y22','P22')
    sums=[ct.summing_junction(['r1','-y1'],'e1'),ct.summing_junction(['r2','-y2'],'e2'),
          ct.summing_junction(['v1','d12'],'u1'),ct.summing_junction(['d21','v2'],'u2'),
          ct.summing_junction(['y11','y12'],'y1'),ct.summing_junction(['y21','y22'],'y2')]
    return ct.interconnect(b+sums,inplist=['r1','r2'],outlist=['y1','y2','u1','u2'])
def run(sys,T,t2,N=6001):
    t=np.linspace(0,T,N); r=np.vstack([np.ones_like(t),(t>=t2).astype(float)])
    res=ct.forced_response(sys,t,r); return t,r,res.outputs
def metrics(t,y,t2):
    w1=t<t2; w2=t>=t2
    def ts(tt,yy):
        bad=np.where(np.abs(yy-1)>0.02)[0]
        return tt[bad[-1]]-tt[0] if len(bad) else 0.0
    return dict(Mp1=100*(y[0,w1].max()-1),Mp2=100*(y[1,w2].max()-1),
                ts1=ts(t[w1],y[0,w1]),ts2=ts(t[w2],y[1,w2]),
                cross21=np.abs(y[1,w1]).max(),cross12=np.abs(y[0,w2]-y[0,w2][0]).max(),
                ss1=y[0,-1],ss2=y[1,-1])
R={}
def fig(name,curves,t2,ylab,tunit,ylim=None,ulab=('u1','u2')):
    f,ax=plt.subplots(2,1,figsize=(3.5,3.6),sharex=True)
    for lab,(t,r,y),sty in curves:
        ax[0].plot(t,y[0],sty,label=lab); ax[1].plot(t,y[1],sty,label=lab)
    t,r,_=curves[0][1]
    for k in range(2): ax[k].plot(t,r[k],'k:',lw=.9,label='Referencia' if k==0 else None); ax[k].set_ylabel(ylab[k])
    if ylim: 
        for k in range(2): ax[k].set_ylim(*ylim)
    ax[1].set_xlabel(f'Tiempo [{tunit}]'); ax[0].legend(fontsize=6.5,loc='best')
    f.tight_layout(); f.savefig(f'figs/{name}.pdf'); plt.close(f)
import os; os.makedirs('figs',exist_ok=True)
# ================= CP7 =================
Gv=0.1/(0.5*s+1); H11=Gv/(s+0.5); H12=H11
H21=-2.5/((0.5*s+1)*(s+1)); H22=0.5/((0.5*s+1)*(s+1))
z=1/np.sqrt(2); Kl=1/(4*z**2*0.5)  # modulo optimo: KL = 1/(2 Tu) = 1
def PI(K0,Ti): Kp=Kl*Ti/K0; return Kp,Kp*(Ti*s+1)/(Ti*s)
T,t2=40,20
# Bristol: loop1 H<-m2, loop2 T3<-m1
P=[[H12,H11],[H22,H21]]
Kp1,C1=PI(0.2,2); Kp2,C2=PI(-2.5,1)
D12=-1.0; D21=-(0.5)/(-2.5)  # -P21/P22 with P21=H22,P22=H21
Kp1r,C1r=PI(0.2*1.2,2); Kp2r,C2r=PI(-2.5*1.2,1)
cases={'7B_noint':loop(P,C1,C2,kint=0),'7B_int':loop(P,C1,C2),'7B_dec':loop(P,C1,C2,D12,D21),'7B_decr':loop(P,C1r,C2r,D12,D21)}
out={k:run(v,T,t2) for k,v in cases.items()}
for k in out: R[k]=metrics(out[k][0],out[k][2],t2)
R['7B_gains']=dict(Kp1=Kp1,Kp2=Kp2,Kp1r=Kp1r,Kp2r=Kp2r,D12=D12,D21=D21)
yl=('$H$ [m]','$T_3$ [°C]')
fig('cp7_bristol_ef',[('Sin interacción',out['7B_noint'],'b-'),('Con interacción',out['7B_int'],'r--')],t2,yl,'min')
fig('cp7_bristol_hk',[('Desacop. + $C$ orig. (h)',out['7B_dec'],'r--'),('Desacop. + $C$ rediseñ. (k)',out['7B_decr'],'b-')],t2,yl,'min')
# manipulated vars figure for bristol with interaction vs decoupled
f,ax=plt.subplots(2,1,figsize=(3.5,3.2),sharex=True)
for k,lab,st in [('7B_int','Con interacción','r--'),('7B_decr','Desacoplado (k)','b-')]:
    t,r,y=out[k]; ax[0].plot(t,y[3],st,label=lab); ax[1].plot(t,y[2],st,label=lab)
ax[0].set_ylabel('$\\Delta m_1$ [V]'); ax[1].set_ylabel('$\\Delta m_2$ [V]'); ax[1].set_xlabel('Tiempo [min]'); ax[0].legend(fontsize=6.5)
f.tight_layout(); f.savefig('figs/cp7_bristol_u.pdf'); plt.close(f)
for k in ['7B_int','7B_dec','7B_decr']: R[k+'_poles']=[str(np.round(p,4)) for p in np.sort_complex(cases[k].poles())]
# No Bristol: loop1 H<-m1, loop2 T3<-m2
Pn=[[H11,H12],[H21,H22]]
Kp1n,C1n=PI(0.2,2); Kp2n,C2n=PI(0.5,1)
D12n=-1.0; D21n=2.5/0.5
Kp1nr,C1nr=PI(0.2*6,2); Kp2nr,C2nr=PI(0.5*6,1)
casesn={'7N_noint':loop(Pn,C1n,C2n,kint=0),'7N_int':loop(Pn,C1n,C2n),'7N_dec':loop(Pn,C1n,C2n,D12n,D21n),'7N_decr':loop(Pn,C1nr,C2nr,D12n,D21n)}
outn={k:run(v,T,t2) for k,v in casesn.items()}
for k in outn: R[k]=metrics(outn[k][0],outn[k][2],t2)
R['7N_gains']=dict(Kp1=Kp1n,Kp2=Kp2n,Kp1r=Kp1nr,Kp2r=Kp2nr,D12=D12n,D21=D21n)
fig('cp7_nob_m',[('Sin interacción',outn['7N_noint'],'b-')],t2,yl,'min')
tn,rn,yn=outn['7N_int']; mk=tn<=t2
fig('cp7_nob_n',[('Con interacción (inestable)',(tn[mk],rn[:,mk],yn[:,mk]),'r-')],t2,yl,'min')
fig('cp7_nob_ps',[('Desacop. + $C$ orig. (p)',outn['7N_dec'],'r--'),('Desacop. + $C$ rediseñ. (s)',outn['7N_decr'],'b-')],t2,yl,'min')
f,ax=plt.subplots(2,1,figsize=(3.5,3.2),sharex=True)
for k,lab,st in [('7B_decr','Bristol ($m_2\\to H$, $m_1\\to T_3$)','b-'),('7N_decr','No Bristol ($m_1\\to H$, $m_2\\to T_3$)','r--')]:
    t,r,y=(out if k in out else outn)[k]
    um1 = y[3] if k.startswith('7B') else y[2]; um2 = y[2] if k.startswith('7B') else y[3]
    ax[0].plot(t,um1,st,label=lab); ax[1].plot(t,um2,st,label=lab)
ax[0].set_ylabel('$\\Delta m_1$ [V]'); ax[1].set_ylabel('$\\Delta m_2$ [V]'); ax[1].set_xlabel('Tiempo [min]'); ax[0].legend(fontsize=6)
f.tight_layout(); f.savefig('figs/cp7_cmp_u.pdf'); plt.close(f)
for k in ['7N_int','7N_dec','7N_decr']: R[k+'_poles']=[str(np.round(p,4)) for p in np.sort_complex(casesn[k].poles())]
# ================= CP8 =================
g=1/(s+1); T,t2=100,50
def PC(k): return (s+1)/(k*0.5*s)
Pc=[[5*g,4*g],[4*g,3*g]]
c8={'8C_noint':loop(Pc,PC(5),PC(3),kint=0),'8C_int':loop(Pc,PC(5),PC(3))}
Pb=[[4*g,5*g],[3*g,4*g]]
c8.update({'8B_noint':loop(Pb,PC(4),PC(4),kint=0),'8B_int':loop(Pb,PC(4),PC(4)),
  '8B_dec':loop(Pb,PC(4),PC(4),-5/4,-3/4),'8B_decr':loop(Pb,PC(0.25),PC(0.25),-5/4,-3/4)})
o8={k:run(v,T,t2,20001) for k,v in c8.items()}
for k in o8: R[k]=metrics(o8[k][0],o8[k][2],t2)
for k in c8: R[k+'_poles']=[str(np.round(p,4)) for p in np.sort_complex(c8[k].poles())]
yl8=('$Y_1$','$Y_2$')
fig('cp8_b',[('Sin interacción',o8['8C_noint'],'b-'),('Con interacción',o8['8C_int'],'r--')],t2,yl8,'s',ylim=(-1.5,3))
fig('cp8_c',[('Sin interacción',o8['8B_noint'],'b-'),('Con interacción',o8['8B_int'],'r--')],t2,yl8,'s')
fig('cp8_de',[('Desacop. + $C$ orig. (d)',o8['8B_dec'],'r--'),('Desacop. + $C$ rediseñ. (e)',o8['8B_decr'],'b-')],t2,yl8,'s')
# zoom first 5 s of design validation
f,ax=plt.subplots(1,1,figsize=(3.5,2.0))
t,r,y=o8['8B_decr']; ax.plot(t,y[0],'b-',label='$Y_1$ (e)'); t,r,y=o8['8B_noint']; ax.plot(t,y[0],'g--',label='$Y_1$ sin interacción (c)')
tt=np.linspace(0,5,200); ax.plot(tt,1-np.exp(-tt/0.5),'k:',label='$1-e^{-t/0.5}$'); ax.set_xlim(0,4); ax.set_xlabel('Tiempo [s]'); ax.legend(fontsize=6.5)
f.tight_layout(); f.savefig('figs/cp8_zoom.pdf'); plt.close(f)
json.dump(R,open('results.json','w'),indent=1,default=float)
for k,v in R.items(): print(k,v)
