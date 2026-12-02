function [C, Kp, Ki] = pi_primer_orden(K0, tau, tau_c)
%PI_PRIMER_ORDEN  PI por cancelacion de polos para G(s) = K0/(tau s + 1).
%   C(s) = (tau s + 1)/(K0 tau_c s)  =>  L(s) = 1/(tau_c s)
%   y el lazo cerrado es  T(s) = 1/(tau_c s + 1)  (1er orden, error ss = 0).
s  = tf('s');
C  = (tau*s + 1)/(K0*tau_c*s);
Kp = tau/(K0*tau_c);
Ki = 1/(K0*tau_c);
end
