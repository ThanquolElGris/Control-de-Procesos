function [Tyr, Tur] = lazo_mimo_lti(P, C1, C2, D12, D21, kint)
%LAZO_MIMO_LTI  Lazo cerrado 2x2 descentralizado con desacopladores.
%   P    : planta 2x2 (tf) ordenada por lazos: y_i <- u_i es P(i,i)
%   C1,C2: controladores de cada lazo
%   D12,D21: desacopladores (0 si no se usan)
%   kint : 1 = con interaccion, 0 = sin interaccion (anula P12 y P21)
%   Tyr  : FT de lazo cerrado  Y(s)/R(s)   (2x2)
%   Tur  : FT de lazo cerrado  U(s)/R(s)   (2x2, mandos a la planta)
P  = [P(1,1) kint*P(1,2); kint*P(2,1) P(2,2)];
C  = [tf(C1) tf(0); tf(0) tf(C2)];
D  = [tf(1) tf(D12); tf(D21) tf(1)];
L  = P*D*C;
Tyr = feedback(L, eye(2));
Tur = feedback(D*C, P);
end
