%% CP8.1 - Control MIMO de una planta 2x2 (arreglo de Bristol y desacopladores)
%  Y1 = 5/(s+1) U1 + 4/(s+1) U2
%  Y2 = 4/(s+1) U1 + 3/(s+1) U2          (tiempo en segundos)
%  Requisito: error ss nulo y respuesta de 1er orden con tau = 0.5 s.
%  Prueba: escalon en Y1sp en t = 0 s y en Y2sp en t = 50 s, durante 100 s.
clear; clc; close all;
carpeta = fileparts(mfilename('fullpath'));
if isempty(carpeta), carpeta = pwd; end
addpath(carpeta);
esOctave = exist('OCTAVE_VERSION', 'builtin') ~= 0;
if esOctave, pkg load control; end
usarSimulink = ~esOctave && ~isempty(ver('simulink'));
if usarSimulink && (~exist(fullfile(carpeta, 'CP8_1_lazo_MIMO.slx'), 'file') || ...
                   ~exist(fullfile(carpeta, 'CP8_1_planta.slx'), 'file'))
    construir_modelos;
end
figdir = fullfile(carpeta, 'figuras');
if ~exist(figdir, 'dir'), mkdir(figdir); end
mdl = 'CP8_1_lazo_MIMO';

s = tf('s');
G = [5 4; 4 3]/(s + 1);
tau = 1;  tau_c = 0.5;
Tfin = 100;  t2 = 50;
ylabs = {'Y_1', 'Y_2'};

%% a) Arreglo de Bristol
K = dcgain(G);
Lambda = bristol(K);
fprintf('a) K =\n'); disp(K); fprintf('   Lambda =\n'); disp(Lambda);
fprintf('   det(K) = %g ,  cond(K) = %.1f\n', det(K), cond(K));
% lambda11 = -15 (<0)  -> NO aparear U1->Y1, U2->Y2
% lambda12 = 16        -> acople sugerido: U2 -> Y1 , U1 -> Y2

% Validacion con el modelo Simulink de la planta (escalon dU1=1 en t=0 y dU2=1 en t=10 s)
if usarSimulink
    load_system('CP8_1_planta');
    sp = sim('CP8_1_planta', 'StopTime', '20', 'ReturnWorkspaceOutputs', 'on');
    yp = sp.get('yp'); tp = sp.tout;
    [tp, iu] = unique(tp, 'last');  yp = yp(iu,:);   % elimina instantes repetidos
    fprintf('   Simulink: efecto de U1 = [%.3f %.3f]   efecto de U2 = [%.3f %.3f]  (deben ser [5 4] y [4 3])\n', ...
        interp1(tp, yp(:,1), 9.99), interp1(tp, yp(:,2), 9.99), ...
        yp(end,1) - interp1(tp, yp(:,1), 9.99), yp(end,2) - interp1(tp, yp(:,2), 9.99));
end

%% b) Acople CONTRARIO a Bristol: U1 -> Y1, U2 -> Y2
PC = G;                                         % orden por lazos (diagonal)
[C1c, Kp1c, Ki1c] = pi_primer_orden(K(1,1), tau, tau_c);
[C2c, Kp2c, Ki2c] = pi_primer_orden(K(2,2), tau, tau_c);
fprintf('b) C1 = %.4f + %.4f/s   C2 = %.4f + %.4f/s\n', Kp1c, Ki1c, Kp2c, Ki2c);
rC0 = simular_caso(mdl, PC, C1c, C2c, 0, 0, 0, Tfin, t2, usarSimulink);
rC1 = simular_caso(mdl, PC, C1c, C2c, 0, 0, 1, Tfin, t2, usarSimulink);
imprimir_metricas('b) Contrario, sin interaccion', rC0.m);
imprimir_metricas('b) Contrario, con interaccion', rC1.m);
TyrC = minreal(rC1.Tyr, 1e-6);
disp('   Y/R con interaccion:'); zpk(TyrC)
pC = pole(minreal(ss(rC1.Tyr), 1e-6)); fprintf('   Polos: %s -> estable = %d\n', num2str(pC.', 4), all(real(pC) < 0));
graficar_caso({rC0, rC1}, {'Sin interaccion', 'Con interaccion'}, {'b-', 'r--'}, ylabs, 's', ...
    'CP8.1 b) Acople contrario a Bristol', fullfile(figdir, 'cp8_b.png'), [-1.5 3]);

%% c) Acople de Bristol: U2 -> Y1, U1 -> Y2
PB = [G(1,2) G(1,1); G(2,2) G(2,1)];            % lazo1: Y1<-U2, lazo2: Y2<-U1
[C1b, Kp1b, Ki1b] = pi_primer_orden(K(1,2), tau, tau_c);
[C2b, Kp2b, Ki2b] = pi_primer_orden(K(2,1), tau, tau_c);
fprintf('c) C1 = %.4f + %.4f/s   C2 = %.4f + %.4f/s\n', Kp1b, Ki1b, Kp2b, Ki2b);
rB0 = simular_caso(mdl, PB, C1b, C2b, 0, 0, 0, Tfin, t2, usarSimulink);
rB1 = simular_caso(mdl, PB, C1b, C2b, 0, 0, 1, Tfin, t2, usarSimulink);
imprimir_metricas('c) Bristol, sin interaccion', rB0.m);
imprimir_metricas('c) Bristol, con interaccion', rB1.m);
TyrB = minreal(rB1.Tyr, 1e-6);
disp('   Y/R con interaccion:'); zpk(TyrB)
pB = pole(minreal(ss(rB1.Tyr), 1e-6)); fprintf('   Polos: %s -> estable = %d\n', num2str(pB.', 4), all(real(pB) < 0));
graficar_caso({rB0, rB1}, {'Sin interaccion', 'Con interaccion'}, {'b-', 'r--'}, ylabs, 's', ...
    'CP8.1 c) Acople de Bristol', fullfile(figdir, 'cp8_c.png'));

%% d) Desacopladores con los controladores de c)
[D12, D21, G11d, G22d] = desacopladores(PB);
disp('d) Desacopladores:'); D12, D21
rBd = simular_caso(mdl, PB, C1b, C2b, D12, D21, 1, Tfin, t2, usarSimulink);
imprimir_metricas('d) Bristol, desacoplado, C de c)', rBd.m);

%% e) FT que enfrentan los controladores y rediseno
disp('e) Planta desacoplada:'); zpk(G11d), zpk(G22d)
[C1r, Kp1r, Ki1r] = pi_primer_orden(dcgain(G11d), tau, tau_c);
[C2r, Kp2r, Ki2r] = pi_primer_orden(dcgain(G22d), tau, tau_c);
fprintf('   C1 = %.4f + %.4f/s   C2 = %.4f + %.4f/s\n', Kp1r, Ki1r, Kp2r, Ki2r);
rBdr = simular_caso(mdl, PB, C1r, C2r, D12, D21, 1, Tfin, t2, usarSimulink);
imprimir_metricas('e) Bristol, desacoplado, C redisenado', rBdr.m);
graficar_caso({rBd, rBdr}, {'Desacop. + C de c)', 'Desacop. + C redisenado'}, {'r--', 'b-'}, ylabs, 's', ...
    'CP8.1 d-e) Acople de Bristol con desacopladores', fullfile(figdir, 'cp8_de.png'));
% Verificacion de la constante de tiempo: y1(tau_c) debe valer 1 - e^-1 = 0.632
fprintf('   y1(0.5 s) = %.4f  (teorico 0.6321)\n', interp1(rBdr.t, rBdr.y(:,1), 0.5));

%% Validacion cruzada Simulink vs LTI
if usarSimulink
    casos = {rC0, rB0, rB1, rBd, rBdr};              % rC1 es inestable
    e = cellfun(@(r) r.err_sl, casos);
    fprintf('Max |y_Simulink - y_LTI| (casos estables) = %.2e\n', max(e));
end
