import sympy as sp
s=sp.symbols('s')
def cl(P,C):
    # P 2x2 loop-ordered plant, C diag
    L=P*C
    T=sp.simplify((sp.eye(2)+L).inv()*L)
    return T
def show(name,P,C):
    T=cl(P,C)
    print('==',name)
    for i in range(2):
        for j in range(2):
            n,d=sp.fraction(sp.factor(sp.together(T[i,j])))
            print(f'T{i+1}{j+1} =',sp.factor(n),'/',sp.expand(d))
    n,d=sp.fraction(sp.together(sp.simplify((sp.eye(2)+P*C).det())))
    print('char num:',sp.factor(n)); 
    print('roots num:',[complex(r) for r in sp.Poly(sp.expand(n),s).nroots()])
    print('roots den:',[complex(r) for r in sp.Poly(sp.expand(d),s).nroots()])
R=sp.Rational
# CP7
Gv=R(1,10)/(R(1,2)*s+1)
H11=Gv/(s+R(1,2)); H12=H11
H21=-R(5,2)/((R(1,2)*s+1)*(s+1)); H22=R(1,2)/((R(1,2)*s+1)*(s+1))
z=1/sp.sqrt(2); Kl=1/(4*z**2*R(1,2))
print('Kl',Kl)
def PI(K0,Ti,Kl): Kp=Kl*Ti/K0; return Kp,Kp*(Ti*s+1)/(Ti*s)
Kp1,C1=PI(R(1,5),2,Kl); Kp2,C2=PI(-R(5,2),1,Kl)
print('Bristol Kp',Kp1,Kp2)
P=sp.Matrix([[H12,H11],[H22,H21]])
show('CP7 bristol interact',P,sp.diag(C1,C2))
Kp1n,C1n=PI(R(1,5),2,Kl); Kp2n,C2n=PI(R(1,2),1,Kl)
print('noBristol Kp',Kp1n,Kp2n)
Pn=sp.Matrix([[H11,H12],[H21,H22]])
show('CP7 nobristol interact',Pn,sp.diag(C1n,C2n))
# CP8
g=1/(s+1)
def PC(k): return (s+1)/(k*R(1,2)*s)
show('CP8 contrario',sp.Matrix([[5*g,4*g],[4*g,3*g]]),sp.diag(PC(5),PC(3)))
show('CP8 bristol',sp.Matrix([[4*g,5*g],[3*g,4*g]]),sp.diag(PC(4),PC(4)))
