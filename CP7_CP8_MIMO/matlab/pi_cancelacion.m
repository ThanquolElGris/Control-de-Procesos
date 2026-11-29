function [C, Kp, Ti, KL] = pi_cancelacion(K0, tau, tau_v, zeta)
%PI_CANCELACION  PI que cancela el polo lento de una planta de 2do orden.
%   Planta:      G(s) = K0 / ((tau_v s + 1)(tau s + 1))
%   Controlador: C(s) = Kp (Ti s + 1)/(Ti s),  con Ti = tau  (cancelacion)
%   Lazo:        L(s) = KL / (s (tau_v s + 1)),  KL = Kp K0 / Ti
%   Ec. caract.: s^2 + s/tau_v + KL/tau_v = 0
%      => wn = sqrt(KL/tau_v),  zeta = 1/(2 sqrt(KL tau_v))
%      => KL = 1/(4 zeta^2 tau_v)
%   El signo de Kp sigue al de K0 (accion directa/inversa).
Ti = tau;
KL = 1/(4*zeta^2*tau_v);
Kp = KL*Ti/K0;
s  = tf('s');
C  = Kp*(Ti*s + 1)/(Ti*s);
end
