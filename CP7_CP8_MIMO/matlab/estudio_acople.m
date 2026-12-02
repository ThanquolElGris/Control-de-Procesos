function E = estudio_acople(mdl, P, Tfin, t2, usarSimulink, titulo, archivo, ylabs, tunidad)
%ESTUDIO_ACOPLE  Estudia un acoplamiento completo (las 4 etapas de la Conf. 8).
%   P : planta 2x2 ORDENADA POR LAZOS (P(i,i) = FT directa del lazo i).
%   Etapas: 1) sin interaccion            2) con interaccion
%           3) desacopladores + C original 4) desacopladores + C redisenado
%   Controladores por modulo optimo (Conf. 3): PI si la FT es de 2do orden,
%   I puro si es de 1er orden.
[C1, ~, ~] = pi_modulo_optimo(P(1,1));
[C2, ~, ~] = pi_modulo_optimo(P(2,2));
[D12, D21, G11, G22] = desacopladores(P);
[C1r, ~, ~] = pi_modulo_optimo(G11);
[C2r, ~, ~] = pi_modulo_optimo(G22);

fprintf('   FT directas:     P11(0) = %.4g   P22(0) = %.4g\n', dcgain(P(1,1)), dcgain(P(2,2)));
fprintf('   Controladores:   C1 -> %s\n                    C2 -> %s\n', txt_controlador(C1), txt_controlador(C2));
fprintf('   Desacopladores:  D12 = %.4g   D21 = %.4g\n', dcgain(D12), dcgain(D21));
fprintf('   Planta desacop.: G11(0) = %.4g   G22(0) = %.4g   (= P_ii(0)/lambda)\n', dcgain(G11), dcgain(G22));
fprintf('   Rediseno:        C1 -> %s\n                    C2 -> %s\n', txt_controlador(C1r), txt_controlador(C2r));

nombres = {'sin interaccion', 'con interaccion', 'desacop. + C original', 'desacop. + C redisenado'};
par = {{C1, C2, 0, 0, 0}, {C1, C2, 0, 0, 1}, {C1, C2, D12, D21, 1}, {C1r, C2r, D12, D21, 1}};
for k = 1:4
    p = par{k};
    r = simular_caso(mdl, P, p{1}, p{2}, p{3}, p{4}, p{5}, Tfin, t2, usarSimulink);
    pl = pole(minreal(ss(r.Tyr), 1e-6));
    pmax = max(real(pl));
    if pmax < -1e-6, est = 'ESTABLE';
    elseif pmax <= 1e-6, est = 'MARGINALMENTE ESTABLE (oscilacion sostenida)';
    else, est = 'INESTABLE'; end
    fprintf('   [%d] %-26s %s\n       polos: %s\n', k, nombres{k}, est, num2str(pl.', 4));
    if pmax < -1e-6, imprimir_metricas(['       ' nombres{k}], r.m); end
    r.polos = pl;  r.estado = est;
    E.r(k) = r;
end
E.C = {C1, C2};  E.D = {D12, D21};  E.G = {G11, G22};  E.Cr = {C1r, C2r};
graficar_caso({E.r(1), E.r(2)}, nombres(1:2), {'b-', 'r--'}, ylabs, tunidad, ...
    [titulo ': sin vs con interaccion'], [archivo '_int.png']);
graficar_caso({E.r(3), E.r(4)}, nombres(3:4), {'r--', 'b-'}, ylabs, tunidad, ...
    [titulo ': con desacopladores'], [archivo '_des.png']);
end
