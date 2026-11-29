%% CP7.3 - Control MIMO de un tanque de mezcla (arreglo de Bristol y desacopladores)
%  Salidas: H (nivel) y T3 (temperatura).  Mandos: M1 (fluido T1) y M2 (fluido T2)
%  Unidades: m, m^3/min, grados C, V. TIEMPO EN MINUTOS (Tv = 30 s = 0.5 min).
%
%  Requiere: Control System Toolbox. Simulink es opcional: si esta disponible
%  se construyen/simulan los modelos .slx y se superponen con la simulacion LTI.
clear; clc; close all;
carpeta = fileparts(mfilename('fullpath'));
if isempty(carpeta), carpeta = pwd; end
addpath(carpeta);
esOctave = exist('OCTAVE_VERSION', 'builtin') ~= 0;
if esOctave, pkg load control; end
usarSimulink = ~esOctave && ~isempty(ver('simulink'));
if usarSimulink && ~exist(fullfile(carpeta, 'CP7_3_lazo_MIMO.slx'), 'file')
    construir_modelos;
end
figdir = fullfile(carpeta, 'figuras');
if ~exist(figdir, 'dir'), mkdir(figdir); end
mdl = 'CP7_3_lazo_MIMO';

%% Datos
T1 = 30;  T2 = 60;  A = 1;  Tv = 30/60;  Kv = 0.1;      % constantes
ho = 1;   F3o = 1;  T3o = 55;  c = 0.5;                  % punto de operacion
s = tf('s');

%% a) Modelo dinamico (ver diagrama en CP7_3_planta_tanque.slx)
Gv  = Kv/(Tv*s + 1);                     % valvulas
H11 = Gv/(A*s + c);                      % H  <- M1
H12 = Gv/(A*s + c);                      % H  <- M2
H21 = (T1 - T3o)*Gv/(A*ho*s + F3o);      % T3 <- M1
H22 = (T2 - T3o)*Gv/(A*ho*s + F3o);      % T3 <- M2
H = [H11 H12; H21 H22];
disp('a) Matriz de transferencia H(s) = [H11 H12; H21 H22]:'); zpk(H)

%% b) Modelo en ganancias estaticas
K = dcgain(H);
fprintf('b) H(0) =\n'); disp(K)
% Validacion con el modelo Simulink de la planta (escalon dM1=1 en t=0 y dM2=1 en t=20 min)
if usarSimulink
    load_system('CP7_3_planta_tanque');
    sp = sim('CP7_3_planta_tanque', 'StopTime', '40', 'ReturnWorkspaceOutputs', 'on');
    yp = sp.get('yp'); tp = sp.tout;
    fprintf('   Simulink: dH(20)=%.4f  dT3(20)=%.4f  | dH(40)-dH(20)=%.4f  dT3(40)-dT3(20)=%.4f\n', ...
        interp1(tp, yp(:,1), 19.99), interp1(tp, yp(:,2), 19.99), ...
        yp(end,1) - interp1(tp, yp(:,1), 19.99), yp(end,2) - interp1(tp, yp(:,2), 19.99));
end

%% c) Arreglo de Bristol
Lambda = bristol(K);
fprintf('c) Lambda =\n'); disp(Lambda)
% lambda12 = lambda21 = 5/6 > 0.5  ->  acople sugerido:  M2 -> H ,  M1 -> T3
% H21 < 0 : el lazo M1 -> T3 es de accion INVERSA -> controlador con Kp < 0.

%% d) Controladores para el acople de Bristol (FT directas)
% Orden por lazos: lazo 1 = H <- M2 (P11 = H12), lazo 2 = T3 <- M1 (P22 = H21)
PB = [H12 H11; H22 H21];
zeta = 0.75;                                   % Mp = 2.84 % < 4 %
Mp_teo = 100*exp(-pi*zeta/sqrt(1 - zeta^2));
[C1B, Kp1B, Ti1B] = pi_cancelacion(Kv/c,               A/c,      Tv, zeta);
[C2B, Kp2B, Ti2B] = pi_cancelacion((T1-T3o)*Kv/F3o,    A*ho/F3o, Tv, zeta);
fprintf('d) zeta=%.2f -> Mp teorico=%.2f %%\n   C_H : Kp=%.4f Ti=%.2f min\n   C_T3: Kp=%.4f Ti=%.2f min\n', ...
    zeta, Mp_teo, Kp1B, Ti1B, Kp2B, Ti2B);

Tfin = 30;  t2 = 15;                           % r_H en t=0, r_T3 en t=15 min
ylabs = {'H [m]', 'T_3 [°C]'};

%% e) Sin interaccion   y   f) con interaccion
rB0 = simular_caso(mdl, PB, C1B, C2B, 0, 0, 0, Tfin, t2, usarSimulink);
rB1 = simular_caso(mdl, PB, C1B, C2B, 0, 0, 1, Tfin, t2, usarSimulink);
imprimir_metricas('e) Bristol, sin interaccion', rB0.m);
imprimir_metricas('f) Bristol, con interaccion', rB1.m);
graficar_caso({rB0, rB1}, {'Sin interaccion', 'Con interaccion'}, {'b-', 'r--'}, ylabs, 'min', ...
    'CP7.3 e-f) Acople de Bristol', fullfile(figdir, 'cp7_bristol_ef.png'));

%% g) FT Y/R con interaccion, polos y estabilidad
TyrB = minreal(rB1.Tyr, 1e-6);
disp('g) Y(s)/R(s) con interaccion (acople Bristol):'); zpk(TyrB)
pB = pole(minreal(ss(rB1.Tyr), 1e-6));
fprintf('   Polos: '); fprintf('%s  ', num2str(pB.', 4)); fprintf('\n');
fprintf('   Estable: %d\n', all(real(pB) < 0));

%% h) Desacopladores + controladores de d)
[D12B, D21B, G11B, G22B] = desacopladores(PB);
disp('h) Desacopladores:'); D12B, D21B
rBd = simular_caso(mdl, PB, C1B, C2B, D12B, D21B, 1, Tfin, t2, usarSimulink);
imprimir_metricas('h) Bristol, desacoplado, C de d)', rBd.m);

%% i) FT directa de la planta desacoplada
disp('i) Planta desacoplada:'); zpk(G11B), zpk(G22B)

%% j) Rediseno sobre la planta desacoplada
[C1Br, Kp1Br, Ti1Br] = pi_cancelacion(dcgain(G11B), A/c,      Tv, zeta);
[C2Br, Kp2Br, Ti2Br] = pi_cancelacion(dcgain(G22B), A*ho/F3o, Tv, zeta);
fprintf('j) C_H : Kp=%.4f Ti=%.2f |  C_T3: Kp=%.4f Ti=%.2f\n', Kp1Br, Ti1Br, Kp2Br, Ti2Br);

%% k) Desempeno con desacopladores y controladores redisenados
rBdr = simular_caso(mdl, PB, C1Br, C2Br, D12B, D21B, 1, Tfin, t2, usarSimulink);
imprimir_metricas('k) Bristol, desacoplado, C redisenado', rBdr.m);
graficar_caso({rBd, rBdr}, {'Desacop. + C de d)', 'Desacop. + C redisenado'}, {'r--', 'b-'}, ylabs, 'min', ...
    'CP7.3 h-k) Acople de Bristol desacoplado', fullfile(figdir, 'cp7_bristol_hk.png'));

%% ================= Acople NO sugerido por Bristol =================
% lazo 1 = H <- M1 (P11 = H11), lazo 2 = T3 <- M2 (P22 = H22)
PN = [H11 H12; H21 H22];

%% l) Controladores para las FT directas
[C1N, Kp1N, Ti1N] = pi_cancelacion(Kv/c,            A/c,      Tv, zeta);
[C2N, Kp2N, Ti2N] = pi_cancelacion((T2-T3o)*Kv/F3o, A*ho/F3o, Tv, zeta);
fprintf('l) C_H : Kp=%.4f Ti=%.2f |  C_T3: Kp=%.4f Ti=%.2f\n', Kp1N, Ti1N, Kp2N, Ti2N);

%% m) Sin interaccion   y   n) con interaccion
rN0 = simular_caso(mdl, PN, C1N, C2N, 0, 0, 0, Tfin, t2, usarSimulink);
rN1 = simular_caso(mdl, PN, C1N, C2N, 0, 0, 1, Tfin, t2, usarSimulink);
imprimir_metricas('m) No Bristol, sin interaccion', rN0.m);
imprimir_metricas('n) No Bristol, con interaccion', rN1.m);
graficar_caso({rN0}, {'Sin interaccion'}, {'b-'}, ylabs, 'min', ...
    'CP7.3 m) Acople no Bristol, sin interaccion', fullfile(figdir, 'cp7_nob_m.png'));
graficar_caso({rN1}, {'Con interaccion'}, {'r-'}, ylabs, 'min', ...
    'CP7.3 n) Acople no Bristol, con interaccion', fullfile(figdir, 'cp7_nob_n.png'));

%% o) FT Y/R con interaccion, polos y estabilidad
TyrN = minreal(rN1.Tyr, 1e-6);
disp('o) Y(s)/R(s) con interaccion (acople no Bristol):'); zpk(TyrN)
pN = pole(minreal(ss(rN1.Tyr), 1e-6));
fprintf('   Polos: '); fprintf('%s  ', num2str(pN.', 4)); fprintf('\n');
fprintf('   Estable: %d\n', all(real(pN) < 0));

%% p) Desacopladores + controladores de l)
[D12N, D21N, G11N, G22N] = desacopladores(PN);
disp('p) Desacopladores:'); D12N, D21N
rNd = simular_caso(mdl, PN, C1N, C2N, D12N, D21N, 1, Tfin, t2, usarSimulink);
imprimir_metricas('p) No Bristol, desacoplado, C de l)', rNd.m);

%% q) FT directa de la planta desacoplada
disp('q) Planta desacoplada:'); zpk(G11N), zpk(G22N)

%% r) Rediseno
[C1Nr, Kp1Nr, Ti1Nr] = pi_cancelacion(dcgain(G11N), A/c,      Tv, zeta);
[C2Nr, Kp2Nr, Ti2Nr] = pi_cancelacion(dcgain(G22N), A*ho/F3o, Tv, zeta);
fprintf('r) C_H : Kp=%.4f Ti=%.2f |  C_T3: Kp=%.4f Ti=%.2f\n', Kp1Nr, Ti1Nr, Kp2Nr, Ti2Nr);

%% s) Desempeno y comparacion con el acople de Bristol
rNdr = simular_caso(mdl, PN, C1Nr, C2Nr, D12N, D21N, 1, Tfin, t2, usarSimulink);
imprimir_metricas('s) No Bristol, desacoplado, C redisenado', rNdr.m);
graficar_caso({rNd, rNdr}, {'Desacop. + C de l)', 'Desacop. + C redisenado'}, {'r--', 'b-'}, ylabs, 'min', ...
    'CP7.3 p-s) Acople no Bristol desacoplado', fullfile(figdir, 'cp7_nob_ps.png'));
% Esfuerzo de control (mandos reales M1, M2) en ambos acoples desacoplados
f = figure('Color', 'w');
subplot(2,1,1); plot(rBdr.t, rBdr.u(:,2), 'b-', rNdr.t, rNdr.u(:,1), 'r--', 'LineWidth', 1.4);
grid on; ylabel('\Delta M_1 [V]'); legend('Bristol', 'No Bristol', 'Location', 'best');
title('CP7.3 s) Esfuerzo de control con desacopladores');
subplot(2,1,2); plot(rBdr.t, rBdr.u(:,1), 'b-', rNdr.t, rNdr.u(:,2), 'r--', 'LineWidth', 1.4);
grid on; ylabel('\Delta M_2 [V]'); xlabel('Tiempo [min]');
print(f, fullfile(figdir, 'cp7_cmp_u.png'), '-dpng', '-r150');
fprintf('   max|M| Bristol = %.3f V   |  max|M| no Bristol = %.3f V\n', ...
    max(abs(rBdr.u(:))), max(abs(rNdr.u(:))));

%% Pregunta final: rango de T3o para que el mejor acople sea F1->H, F2->T3
% lambda11 = (T2-T3o)/(T2-T1)  >  0.5   <=>   T3o < (T1+T2)/2
T3v = linspace(T1, T2, 301);
l11 = (T2 - T3v)/(T2 - T1);
fprintf('Final) lambda11 = (T2-T3o)/(T2-T1);  F1->H, F2->T3 si %g < T3o < %g C\n', T1, (T1+T2)/2);
f = figure('Color', 'w');
plot(T3v, l11, 'b-', T3v, 1 - l11, 'r--', 'LineWidth', 1.4); hold on;
plot([T1 T2], [0.5 0.5], 'k:', [1 1]*(T1+T2)/2, [0 1], 'k:');
grid on; xlabel('T_{3o} [°C]'); ylabel('\lambda');
legend('\lambda_{11} (F_1\rightarrowH, F_2\rightarrowT_3)', '\lambda_{12} (F_2\rightarrowH, F_1\rightarrowT_3)', 'Location', 'best');
print(f, fullfile(figdir, 'cp7_lambda_T3o.png'), '-dpng', '-r150');

%% Validacion cruzada Simulink vs LTI
if usarSimulink
    casos = {rB0, rB1, rBd, rBdr, rN0, rNd, rNdr};   % rN1 es inestable (diverge)
    e = cellfun(@(r) r.err_sl, casos);
    fprintf('Max |y_Simulink - y_LTI| (casos estables) = %.2e\n', max(e));
end
