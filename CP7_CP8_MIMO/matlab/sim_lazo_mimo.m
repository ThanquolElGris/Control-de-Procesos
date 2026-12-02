function res = sim_lazo_mimo(mdl, P, C1, C2, D12, D21, kint, Tfin, t2)
%SIM_LAZO_MIMO  Corre el modelo Simulink generico de lazo MIMO 2x2.
%   Los parametros se cargan en el Model Workspace del modelo, de modo que
%   tras correr el script el modelo puede abrirse y correrse a mano (boton
%   Run) con el ultimo caso simulado.
if ~bdIsLoaded(mdl)
    if ~exist([mdl '.slx'], 'file'), construir_modelos; end
    load_system(mdl);
end
v = struct();
[v.P11n, v.P11d] = num_den(P(1,1));  [v.P12n, v.P12d] = num_den(P(1,2));
[v.P21n, v.P21d] = num_den(P(2,1));  [v.P22n, v.P22d] = num_den(P(2,2));
[v.C1n,  v.C1d ] = num_den(C1);      [v.C2n,  v.C2d ] = num_den(C2);
[v.D12n, v.D12d, v.kdes12] = num_den_des(D12);
[v.D21n, v.D21d, v.kdes21] = num_den_des(D21);
v.kint = kint;
v.t_r1 = 0;  v.A_r1 = 1;  v.t_r2 = t2;  v.A_r2 = 1;
% Los parametros se escriben en el Model Workspace (tiene prioridad sobre
% el workspace base), asi el modelo queda listo para correrse a mano.
mws = get_param(mdl, 'ModelWorkspace');
f = fieldnames(v);
for k = 1:numel(f)
    assignin(mws, f{k}, v.(f{k}));
end
out = sim(mdl, 'StopTime', num2str(Tfin), 'MaxStep', num2str(Tfin/2000), ...
          'ReturnWorkspaceOutputs', 'on');
res.t = out.tout;
res.y = out.get('y');
res.u = out.get('u');
res.r = out.get('r');
end

function [n, d] = num_den(G)
[n, d] = tfdata(tf(G), 'v');
i = find(abs(n) > 0, 1);
if isempty(i), n = 0; else, n = n(i:end); end
end

function [n, d, k] = num_den_des(D)
% Si el desacoplador es nulo se pone 1/1 y ganancia 0 (evita numerador 0)
if isnumeric(D) && all(D(:) == 0)
    n = 1; d = 1; k = 0;
else
    [n, d] = num_den(D); k = 1;
end
end
