# Figuras del CP8.2 (replica de CP8_2.m) para la guia de estudio
import numpy as np, control as ct, matplotlib, warnings; matplotlib.use('Agg'); warnings.filterwarnings('ignore')
import matplotlib.pyplot as plt, os
plt.rcParams.update({'font.size':9,'font.family':'serif','axes.grid':True,'grid.alpha':.3,'lines.linewidth':1.3})
s=ct.tf('s')
def loop(P,C1,C2,D12=0,D21=0,kint=1.0):
    b=[]
    def blk(sys,i,o,n): b.append(ct.tf2io(ct.tf(sys),inputs=i,outputs=o,name=n))
    blk(C1,'e1','v1','C1'); blk(C2,'e2','v2','C2')
    blk(ct.tf([D12],[1]),'v2','d12','D12'); blk(ct.tf([D21],[1]),'v1','d21','D21')
    blk(P[0][0],'u1','y11','P11'); blk(kint*P[0][1],'u2','y12','P12')
    blk(kint*P[1][0],'u1','y21','P21'); blk(P[1][1],'u2','y22','P22')
    sums=[ct.summing_junction(['r1','-y1'],'e1'),ct.summing_junction(['r2','-y2'],'e2'),
          ct.summing_junction(['v1','d12'],'u1'),ct.summing_junction(['d21','v2'],'u2'),
          ct.summing_junction(['y11','y12'],'y1'),ct.summing_junction(['y21','y22'],'y2')]
    return ct.interconnect(b+sums,inplist=['r1','r2'],outlist=['y1','y2'])
def mo(K,T1=None,Tu=0.5):
    return 1/(2*K*Tu*s) if T1 is None else T1/(2*K*Tu)*(T1*s+1)/(T1*s)
T,t2=30,15; t=np.linspace(0,T,6001); r=np.vstack([np.ones_like(t),(t>=t2)*1.0])
Gv=1/(0.5*s+1); F3o,T3o=2,60
H=[[Gv,Gv],[(80-T3o)/(4*s+F3o)*Gv,(20-T3o)/(4*s+F3o)*Gv]]
os.makedirs('figs',exist_ok=True)
def fig(name,curves):
    f,ax=plt.subplots(2,1,figsize=(5,3.6),sharex=True)
    for lab,sys,sty in curves:
        y=ct.forced_response(sys,t,r).outputs
        ax[0].plot(t,y[0],sty,label=lab); ax[1].plot(t,y[1],sty,label=lab)
    for k in range(2): ax[k].plot(t,r[k],'k:',lw=.9)
    ax[0].set_ylabel('$F_3$ [L/s]'); ax[1].set_ylabel('$T_3$ [°C]'); ax[1].set_xlabel('Tiempo [s]'); ax[0].legend(fontsize=7)
    f.tight_layout(); f.savefig(f'figs/{name}.pdf'); plt.close(f)
# Bristol punto b: M1->F3 (P11=H11, I Ki=1), M2->T3 (P22=H22, PI Kc=-0.1 Ti=2)
PB=H; C1=mo(1); C2=mo(-20,2)
fig('cp8_2_b_bristol_int',[('Sin interacción',loop(PB,C1,C2,kint=0),'b-'),('Con interacción',loop(PB,C1,C2),'r--')])
fig('cp8_2_b_bristol_des',[('Desacop. + $C$ orig.',loop(PB,C1,C2,-1,0.5),'r--'),('Desacop. + $C$ rediseñ.',loop(PB,mo(1.5),mo(-30,2),-1,0.5),'b-')])
# Contrario punto b: M2->F3, M1->T3
PC=[[H[0][1],H[0][0]],[H[1][1],H[1][0]]]
fig('cp8_2_b_contrario_int',[('Sin interacción',loop(PC,mo(1),mo(10,2),kint=0),'b-'),('Con interacción (oscilación sostenida)',loop(PC,mo(1),mo(10,2)),'r--')])
