%% CP8.2 - Tanque cerrado de mezcla (masa constante): F3 y T3
%  F1 = M1/(Tv s+1),  F2 = M2/(Tv s+1),  F3 = F1 + F2
%  T3 = [(T1-T3o) F1 + (T2-T3o) F2] / (V s + F3o)
%  Unidades: L, L/s, grados C. TIEMPO EN SEGUNDOS.
%  Controladores: modulo optimo (Conf. 3). Estudio de las 4 etapas en
%  ESTUDIO_ACOPLE para el acople de Bristol y para el contrario, en los dos
%  puntos de operacion (incisos e-n y su repeticion para el punto c).
clear; clc; close all;
carpeta = fileparts(mfilename('fullpath'));
if isempty(carpeta), carpeta = pwd; end
addpath(carpeta);
esOctave = exist('OCTAVE_VERSION', 'builtin') ~= 0;
if esOctave, pkg load control; end
usarSimulink = ~esOctave && ~isempty(ver('simulink'));
if usarSimulink && ~exist(fullfile(carpeta, 'CP8_2_lazo_MIMO.slx'), 'file')
    construir_modelos;
end
figdir = fullfile(carpeta, 'figuras');
if ~exist(figdir, 'dir'), mkdir(figdir); end
mdl = 'CP8_2_lazo_MIMO';

%% Datos
T1 = 80;  T2 = 20;  V = 4;  Tv = 0.5;          % C, C, L, s
s = tf('s');
Gv = 1/(Tv*s + 1);                              % valvulas de ganancia unitaria
modelo = @(F3o, T3o) [Gv, Gv; (T1-T3o)/(V*s+F3o)*Gv, (T2-T3o)/(V*s+F3o)*Gv];   % salidas [F3; T3]

%% a) Diagrama en bloques: ver CP8_2_planta_tanque.slx
% Balance de masa (tanque cerrado, V cte):   F3 = F1 + F2
% Balance de energia:  V dT3/dt = F1 T1 + F2 T2 - F3 T3
%   linealizado:       V s T3 = (T1-T3o) F1 + (T2-T3o) F2 - F3o T3

%% b), c), d) Mejor acoplamiento segun el punto de operacion
ops = struct('nombre', {'b) F3o = 2 L/s, T3o = 60 C', 'c) F3o = 4 L/s, T3o = 40 C'}, ...
             'F3o', {2, 4}, 'T3o', {60, 40}, 'tag', {'b', 'c'});
for k = 1:2
    H = modelo(ops(k).F3o, ops(k).T3o);
    K = dcgain(H);  L = bristol(K);
    F1o = ops(k).F3o*(ops(k).T3o - T2)/(T1 - T2);
    fprintf('%s:  F1o = %.4g, F2o = %.4g L/s\n   K = [%g %g; %g %g]   Lambda = [%.4f %.4f; %.4f %.4f]\n', ...
        ops(k).nombre, F1o, ops(k).F3o - F1o, K', L');
    if L(1,1) >= 0.5
        fprintf('   -> Bristol: M1 -> F3, M2 -> T3 (lambda = %.4f)\n', L(1,1));
    else
        fprintf('   -> Bristol: M2 -> F3, M1 -> T3 (lambda = %.4f)\n', L(1,2));
    end
    ops(k).H = H;  ops(k).L = L;
end
% d) lambda11 = (T3o - T2)/(T1 - T2) = F1o/F3o : solo depende de T3o (no de F3o)
%    M1 (caliente) -> F3  conviene si T3o > (T1+T2)/2 = 50 C
fprintf('d) lambda11 = (T3o-T2)/(T1-T2) = F1o/F3o.  M1->F3 si T3o > %g C;  M2->F3 si T3o < %g C\n', ...
    (T1+T2)/2, (T1+T2)/2);
T3v = linspace(T2, T1, 241);  l11 = (T3v - T2)/(T1 - T2);
f = figure('Color', 'w');  try, theme(f, 'light'); end
plot(T3v, l11, 'b-', T3v, 1 - l11, 'r--', 'LineWidth', 1.4); hold on;
plot([T2 T1], [0.5 0.5], 'k:', [50 50], [0 1], 'k:', [60 40], [2/3 1/3], 'ko');
grid on; xlabel('T_{3o} [°C]'); ylabel('\lambda');
legend('\lambda_{11} (M_1\rightarrowF_3, M_2\rightarrowT_3)', '\lambda_{12} (M_2\rightarrowF_3, M_1\rightarrowT_3)', 'Location', 'best');
title('CP8.2 d) Ganancia relativa vs. temperatura de operacion');
print(f, fullfile(figdir, 'cp8_2_lambda.png'), '-dpng', '-r150');

%% e) a n) para cada punto de operacion
% Con modulo optimo en ambos lazos, C_i P_ii = 1/(s(0.5 s + 1)) y la ec. caracteristica
% con interaccion es  s^4 + 4 s^3 + 8 s^2 + 8 s + 4/lambda = 0  -> estable si lambda > 1/3.
Tfin = 30;  t2 = 15;                            % r_F3 en t = 0, r_T3 en t = 15 s
ylabs = {'F_3 [L/s]', 'T_3 [°C]'};
for k = 1:2
    H = ops(k).H;
    PD = H;                                     % diagonal:     M1 -> F3, M2 -> T3
    PA = [H(1,2) H(1,1); H(2,2) H(2,1)];        % antidiagonal: M2 -> F3, M1 -> T3
    if ops(k).L(1,1) >= 0.5
        PB = PD;  PC = PA;  nb = 'M1->F3, M2->T3';  nc = 'M2->F3, M1->T3';  lb = ops(k).L(1,1);
    else
        PB = PA;  PC = PD;  nb = 'M2->F3, M1->T3';  nc = 'M1->F3, M2->T3';  lb = ops(k).L(1,2);
    end
    fprintf('\n================ Punto %s ================\n', ops(k).nombre);
    fprintf('--- e) a i) Acople de Bristol (%s), lambda = %.4f ---\n', nb, lb);
    ops(k).B = estudio_acople(mdl, PB, Tfin, t2, usarSimulink, ...
        sprintf('CP8.2 (%s) Bristol %s', ops(k).tag, nb), fullfile(figdir, ['cp8_2_' ops(k).tag '_bristol']), ylabs, 's');
    fprintf('   s^4+4s^3+8s^2+8s+4/lambda: raices = %s\n', mat2str(roots([1 4 8 8 4/lb]).', 4));
    fprintf('--- j) a n) Acople contrario (%s), lambda = %.4f ---\n', nc, 1 - lb);
    ops(k).C = estudio_acople(mdl, PC, Tfin, t2, usarSimulink, ...
        sprintf('CP8.2 (%s) contrario %s', ops(k).tag, nc), fullfile(figdir, ['cp8_2_' ops(k).tag '_contrario']), ylabs, 's');
    fprintf('   s^4+4s^3+8s^2+8s+4/lambda: raices = %s\n', mat2str(roots([1 4 8 8 4/(1-lb)]).', 4));
end

%% Comparacion final de los dos acoples con desacopladores y rediseno
for k = 1:2
    d = max(abs(ops(k).B.r(4).y(:) - ops(k).C.r(4).y(:)));
    fprintf('Punto %s: diferencia max. entre acoples desacoplados y redisenados = %.2g\n', ops(k).tag, d);
end
