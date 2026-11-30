function res = simular_caso(mdl, P, C1, C2, D12, D21, kint, Tfin, t2, usarSimulink)
%SIMULAR_CASO  Simula el lazo MIMO ante r1 = escalon(0) y r2 = escalon(t2).
%   Siempre simula el modelo LTI (lsim). Si usarSimulink = true, ademas
%   simula el modelo Simulink MDL con los mismos parametros y guarda la
%   diferencia maxima entre ambas respuestas (validacion cruzada).
t = linspace(0, Tfin, 4001)';
r = [ones(size(t)), double(t >= t2)];
[Tyr, Tur] = lazo_mimo_lti(P, C1, C2, D12, D21, kint);
res.t = t;  res.r = r;
res.y = lsim(Tyr, r, t);
res.u = lsim(Tur, r, t);
res.Tyr = Tyr;
res.m = metricas(t, res.y, t2);
res.sl = [];
if nargin >= 10 && usarSimulink
    sl = sim_lazo_mimo(mdl, P, C1, C2, D12, D21, kint, Tfin, t2);
    % Simulink puede repetir instantes de tiempo en los escalones: se eliminan
    [tu, iu] = unique(sl.t, 'last');
    ysl = interp1(tu, sl.y(iu,:), t);
    res.sl = sl;
    res.err_sl = max(abs(ysl(:) - res.y(:)));
end
end
