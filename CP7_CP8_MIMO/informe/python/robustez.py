# Robustez CP7.3 s): planta real con fila de T3 escalada (error en (Ti-T3o)), desacopladores/controladores nominales
import numpy as np, control as ct, warnings; warnings.filterwarnings('ignore')
from sim import loop, run, metrics, PI
s=ct.tf('s'); Gv=0.1/(0.5*s+1); H11=Gv/(s+0.5)
for e1,e2 in [(1.2,1.0),(0.8,1.0),(1.0,1.2),(1.0,0.8)]:
    H21=-2.5*e1/((0.5*s+1)*(s+1)); H22=0.5*e2/((0.5*s+1)*(s+1))
    PB=[[H11,H11],[H22,H21]]; PN=[[H11,H11],[H21,H22]]
    sB=loop(PB,PI(0.24,2)[1],PI(-3,1)[1],-1.0,0.2); sN=loop(PN,PI(1.2,2)[1],PI(3,1)[1],-1.0,5.0)
    mB=metrics(*[run(sB,30,15)[i] for i in (0,2)],15); mN=metrics(*[run(sN,30,15)[i] for i in (0,2)],15)
    print(e1,e2,'B: Mp1=%.1f Mp2=%.1f cross=%.3f stab=%s | N: Mp1=%.1f Mp2=%.1f cross=%.3f stab=%s'%(mB['Mp1'],mB['Mp2'],mB['cross21'],all(sB.poles().real<0),mN['Mp1'],mN['Mp2'],mN['cross21'],all(sN.poles().real<0)))
