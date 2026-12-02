import numpy as np, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
plt.rcParams.update({'font.size':9,'font.family':'serif','axes.grid':True,'grid.alpha':.3})
T=np.linspace(30,60,301); l=(60-T)/30
f,a=plt.subplots(figsize=(3.5,2.1))
a.plot(T,l,'b-',label=r'$\lambda_{11}$ ($F_1\to H$, $F_2\to T_3$)'); a.plot(T,1-l,'r--',label=r'$\lambda_{12}$ ($F_2\to H$, $F_1\to T_3$)')
a.axvline(45,color='k',ls=':'); a.axhline(.5,color='k',ls=':'); a.axvline(55,color='g',lw=.8); a.text(55.5,0.45,'$T_{3o}=55$',fontsize=7,color='g')
a.fill_between([30,45],0,1,color='b',alpha=.07); a.set_xlabel(r'$T_{3o}$ [°C]'); a.set_ylabel(r'$\lambda$'); a.set_xlim(30,60); a.set_ylim(0,1); a.legend(fontsize=6.5,loc='center left')
f.tight_layout(); f.savefig('figs/cp7_lambda_T3o.pdf')
