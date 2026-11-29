function [C, Kc, Ti] = pi_modulo_optimo(G)
%PI_MODULO_OPTIMO  Controlador por modulo optimo (metodo de la Conf. 3).
%   Planta  G(s) = K/((T1 s+1)(Tu s+1)),  con Tu = menor constante de tiempo.
%   PI:     Ti = T1 (cancela el polo lento),  Kc = T1/(2 K Tu)
%   Lazo:   L(s) = 1/(2 Tu s (Tu s+1))
%   LC:     T(s) = 1/(2 Tu^2 s^2 + 2 Tu s + 1)  ->  zeta = 0.707, Mp = 4.3 %
%   Si G es de 1er orden, K/(Tu s+1), se usa un I puro con Ki = 1/(2 K Tu).
%   El signo de Kc sigue al de K (accion directa / inversa).
G = minreal(tf(G));
K = dcgain(G);
T = sort(-1./pole(G), 'descend');
Tu = T(end);
s = tf('s');
if isscalar(T)
    Kc = 0;  Ti = Inf;
    C = 1/(2*K*Tu*s);
else
    Ti = T(1);
    Kc = T(1)/(2*K*Tu);
    C = Kc*(Ti*s + 1)/(Ti*s);
end
end
