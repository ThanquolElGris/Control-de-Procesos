function [D12, D21, G11, G22] = desacopladores(P)
%DESACOPLADORES  Desacopladores de una planta 2x2 (ordenada por lazos).
%   P(1,1) y P(2,2) son las FT directas de cada lazo (ya permutadas segun
%   el acople elegido). Con u = D v,  D = [1 D12; D21 1], se impone que
%   G = P*D sea diagonal:
%      P11 D12 + P12 = 0   ->  D12 = -P12/P11
%      P21 + P22 D21 = 0   ->  D21 = -P21/P22
%   y la planta desacoplada resulta
%      G11 = P11 + P12 D21 = P11 - P12 P21/P22
%      G22 = P22 + P21 D12 = P22 - P21 P12/P11
D12 = minreal(-P(1,2)/P(1,1));
D21 = minreal(-P(2,1)/P(2,2));
G11 = minreal(P(1,1) + P(1,2)*D21);
G22 = minreal(P(2,1)*D12 + P(2,2));
end
