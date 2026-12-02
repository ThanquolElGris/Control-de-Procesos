function construir_modelos()
%CONSTRUIR_MODELOS  Genera (por linea de comandos) los modelos Simulink:
%
%   CP7_3_planta_tanque.slx : diagrama en bloques de la planta del CP7.3
%                             (inciso a) para validar ganancias estaticas.
%   CP7_3_lazo_MIMO.slx     : lazo de control MIMO 2x2 (CP7.3).
%   CP8_1_planta.slx        : planta 2x2 del enunciado del CP8.1.
%   CP8_1_lazo_MIMO.slx     : lazo de control MIMO 2x2 (CP8.1).
%   CP8_2_planta_tanque.slx : diagrama en bloques del tanque cerrado (CP8.2 a).
%   CP8_2_lazo_MIMO.slx     : lazo de control MIMO 2x2 (CP8.2).
%
%   Los modelos de lazo son parametricos: todas las FT se leen de variables
%   (P11n, P11d, ..., C1n, C1d, D12n, D12d, kint, kdes12, ...), que fijan
%   los scripts CP7_3.m y CP8_1.m mediante SIM_LAZO_MIMO.
%
%   Estructura del lazo (u = D v, desacoplador "hacia adelante"):
%
%   r1 -->(+)-e1-> C1 --v1--+-------------->(+)-u1-> [P11  kint*P12] --> y1
%          ^-               '--> D21 --.     ^       [kint*P21  P22]     y2
%          |                           |     | D12 <--.
%   r2 -->(+)-e2-> C2 --v2--+----------|-----'        |
%          ^-               '----------'-->(+)-u2-----'
%
carpeta = fileparts(mfilename('fullpath'));
construir_planta_tanque('CP7_3_planta_tanque', carpeta);
construir_lazo_mimo('CP7_3_lazo_MIMO', carpeta, ...
    'CP7.3 Tanque de mezcla. Tiempo en minutos. Lazo 1 = H, Lazo 2 = T3.');
construir_planta_8_1('CP8_1_planta', carpeta);
construir_lazo_mimo('CP8_1_lazo_MIMO', carpeta, ...
    'CP8.1 Planta 2x2. Tiempo en segundos. Lazo 1 = Y1, Lazo 2 = Y2.');
construir_planta_tanque_cerrado('CP8_2_planta_tanque', carpeta);
construir_lazo_mimo('CP8_2_lazo_MIMO', carpeta, ...
    'CP8.2 Tanque cerrado. Tiempo en segundos. Lazo 1 = F3, Lazo 2 = T3.');
fprintf('Modelos Simulink generados en %s\n', carpeta);
end

% -------------------------------------------------------------------------
function construir_lazo_mimo(mdl, carpeta, descripcion)
if bdIsLoaded(mdl), close_system(mdl, 0); end
archivo = fullfile(carpeta, [mdl '.slx']);
if exist(archivo, 'file'), delete(archivo); end
new_system(mdl);
set_param(mdl, 'Solver', 'ode45', 'RelTol', '1e-6', 'StopTime', '100', ...
          'Description', descripcion);

TF  = 'simulink/Continuous/Transfer Fcn';
SUM = 'simulink/Math Operations/Sum';
GAN = 'simulink/Math Operations/Gain';
add = @(lib, nom, pos, varargin) add_block(lib, [mdl '/' nom], 'Position', pos, varargin{:});

% Referencias
add('simulink/Sources/Step', 'Ref1', [30 85 60 115], 'Time', 't_r1', 'Before', '0', 'After', 'A_r1');
add('simulink/Sources/Step', 'Ref2', [30 435 60 465], 'Time', 't_r2', 'Before', '0', 'After', 'A_r2');
% Comparadores
add(SUM, 'E1', [110 90 130 110], 'Inputs', '|+-', 'IconShape', 'round');
add(SUM, 'E2', [110 440 130 460], 'Inputs', '|+-', 'IconShape', 'round');
% Controladores
add(TF, 'C1', [170 80 260 120], 'Numerator', 'C1n', 'Denominator', 'C1d');
add(TF, 'C2', [170 430 260 470], 'Numerator', 'C2n', 'Denominator', 'C2d');
% Desacopladores
add(TF,  'D21', [300 180 380 220], 'Numerator', 'D21n', 'Denominator', 'D21d');
add(GAN, 'kD21', [400 185 430 215], 'Gain', 'kdes21');
add(TF,  'D12', [300 330 380 370], 'Numerator', 'D12n', 'Denominator', 'D12d');
add(GAN, 'kD12', [400 335 430 365], 'Gain', 'kdes12');
add(SUM, 'U1', [470 90 490 110], 'Inputs', '++');
add(SUM, 'U2', [470 440 490 460], 'Inputs', '++');
% Planta (ordenada por lazos)
add(TF,  'P11', [560 40 650 80],   'Numerator', 'P11n', 'Denominator', 'P11d');
add(TF,  'P12', [560 140 650 180], 'Numerator', 'P12n', 'Denominator', 'P12d');
add(GAN, 'kint12', [680 145 710 175], 'Gain', 'kint');
add(TF,  'P21', [560 330 650 370], 'Numerator', 'P21n', 'Denominator', 'P21d');
add(GAN, 'kint21', [680 335 710 365], 'Gain', 'kint');
add(TF,  'P22', [560 430 650 470], 'Numerator', 'P22n', 'Denominator', 'P22d');
add(SUM, 'Y1', [760 90 780 110], 'Inputs', '++');
add(SUM, 'Y2', [760 440 780 460], 'Inputs', '++');
% Registro
add('simulink/Signal Routing/Mux', 'MuxY', [850 245 855 305], 'Inputs', '2');
add('simulink/Sinks/To Workspace', 'ToY', [900 260 970 290], 'VariableName', 'y', 'SaveFormat', 'Array', 'MaxDataPoints', 'inf');
add('simulink/Sinks/Scope', 'Scope_y', [900 320 930 350]);
add('simulink/Signal Routing/Mux', 'MuxR', [90 245 95 285], 'Inputs', '2');
add('simulink/Sinks/To Workspace', 'ToR', [120 250 180 280], 'VariableName', 'r', 'SaveFormat', 'Array', 'MaxDataPoints', 'inf');
add('simulink/Signal Routing/Mux', 'MuxU', [520 245 525 285], 'Inputs', '2');
add('simulink/Sinks/To Workspace', 'ToU', [450 250 500 280], 'VariableName', 'u', 'SaveFormat', 'Array', 'MaxDataPoints', 'inf');
set_param([mdl '/MuxU'], 'Orientation', 'left');
set_param([mdl '/ToU'],  'Orientation', 'left');
add('simulink/Sinks/Scope', 'Scope_u', [450 290 480 320]);

ln = @(a, b) linea(mdl, a, b);
nombre = @(h, n) set_param(h, 'Name', n);
ln('Ref1/1', 'E1/1');  ln('Ref2/1', 'E2/1');
nombre(ln('E1/1', 'C1/1'), 'e1');  nombre(ln('E2/1', 'C2/1'), 'e2');
nombre(ln('C1/1', 'U1/1'), 'v1');  ln('C1/1', 'D21/1');
nombre(ln('C2/1', 'U2/2'), 'v2');  ln('C2/1', 'D12/1');
ln('D21/1', 'kD21/1');  ln('kD21/1', 'U2/1');
ln('D12/1', 'kD12/1');  ln('kD12/1', 'U1/2');
nombre(ln('U1/1', 'P11/1'), 'u1');  ln('U1/1', 'P21/1');
nombre(ln('U2/1', 'P22/1'), 'u2');  ln('U2/1', 'P12/1');
ln('P11/1', 'Y1/1');  ln('P12/1', 'kint12/1');  ln('kint12/1', 'Y1/2');
ln('P21/1', 'kint21/1');  ln('kint21/1', 'Y2/1');  ln('P22/1', 'Y2/2');
nombre(ln('Y1/1', 'E1/2'), 'y1');  nombre(ln('Y2/1', 'E2/2'), 'y2');
ln('Y1/1', 'MuxY/1');  ln('Y2/1', 'MuxY/2');
ln('MuxY/1', 'ToY/1');  ln('MuxY/1', 'Scope_y/1');
ln('Ref1/1', 'MuxR/1');  ln('Ref2/1', 'MuxR/2');  ln('MuxR/1', 'ToR/1');
ln('U1/1', 'MuxU/1');  ln('U2/1', 'MuxU/2');
ln('MuxU/1', 'ToU/1');  ln('MuxU/1', 'Scope_u/1');

valores_por_defecto(mdl);
save_system(mdl, archivo);
close_system(mdl, 0);
end

% -------------------------------------------------------------------------
function construir_planta_8_1(mdl, carpeta)
% Planta del enunciado del CP8.1: Y1 = 5/(s+1) U1 + 4/(s+1) U2 ; Y2 = 4/(s+1) U1 + 3/(s+1) U2
if bdIsLoaded(mdl), close_system(mdl, 0); end
archivo = fullfile(carpeta, [mdl '.slx']);
if exist(archivo, 'file'), delete(archivo); end
new_system(mdl);
set_param(mdl, 'Solver', 'ode45', 'RelTol', '1e-6', 'StopTime', '20', ...
    'Description', 'CP8.1 Planta 2x2 del enunciado (tiempo en segundos).');
TF  = 'simulink/Continuous/Transfer Fcn';
SUM = 'simulink/Math Operations/Sum';
add = @(lib, nom, pos, varargin) add_block(lib, [mdl '/' nom], 'Position', pos, varargin{:});
add('simulink/Sources/Step', 'dU1', [30 85 60 115],  'Time', '0',  'Before', '0', 'After', '1');
add('simulink/Sources/Step', 'dU2', [30 335 60 365], 'Time', '10', 'Before', '0', 'After', '1');
add(TF, 'G11', [140 80 200 120],   'Numerator', '5', 'Denominator', '[1 1]');
add(TF, 'G21', [140 160 200 200],  'Numerator', '4', 'Denominator', '[1 1]');
add(TF, 'G12', [140 250 200 290],  'Numerator', '4', 'Denominator', '[1 1]');
add(TF, 'G22', [140 330 200 370],  'Numerator', '3', 'Denominator', '[1 1]');
add(SUM, 'SumaY1', [280 90 300 110],  'Inputs', '|++', 'IconShape', 'round');
add(SUM, 'SumaY2', [280 340 300 360], 'Inputs', '++|', 'IconShape', 'round');
add('simulink/Signal Routing/Mux', 'MuxY', [380 195 385 255], 'Inputs', '2');
add('simulink/Sinks/To Workspace', 'ToYp', [430 210 500 240], 'VariableName', 'yp', 'SaveFormat', 'Array', 'MaxDataPoints', 'inf');
add('simulink/Sinks/Scope', 'Scope_Y', [430 270 460 300]);
ln = @(a, b) linea(mdl, a, b);
nombre = @(h, n) set_param(h, 'Name', n);
nombre(ln('dU1/1', 'G11/1'), 'U1');  ln('dU1/1', 'G21/1');
nombre(ln('dU2/1', 'G22/1'), 'U2');  ln('dU2/1', 'G12/1');
ln('G11/1', 'SumaY1/1');  ln('G12/1', 'SumaY1/2');
ln('G21/1', 'SumaY2/1');  ln('G22/1', 'SumaY2/2');
nombre(ln('SumaY1/1', 'MuxY/1'), 'Y1');
nombre(ln('SumaY2/1', 'MuxY/2'), 'Y2');
ln('MuxY/1', 'ToYp/1');  ln('MuxY/1', 'Scope_Y/1');
save_system(mdl, archivo);
close_system(mdl, 0);
end

% -------------------------------------------------------------------------
function construir_planta_tanque_cerrado(mdl, carpeta)
% Diagrama en bloques del tanque cerrado de mezcla (CP8.2 inciso a), en variaciones.
if bdIsLoaded(mdl), close_system(mdl, 0); end
archivo = fullfile(carpeta, [mdl '.slx']);
if exist(archivo, 'file'), delete(archivo); end
new_system(mdl);
set_param(mdl, 'Solver', 'ode45', 'RelTol', '1e-6', 'StopTime', '40', ...
    'Description', 'CP8.2 Tanque cerrado de mezcla en variaciones (tiempo en segundos).');
TF  = 'simulink/Continuous/Transfer Fcn';
SUM = 'simulink/Math Operations/Sum';
GAN = 'simulink/Math Operations/Gain';
add = @(lib, nom, pos, varargin) add_block(lib, [mdl '/' nom], 'Position', pos, varargin{:});

add('simulink/Sources/Step', 'dM1', [30 85 60 115],  'Time', 'tM1', 'Before', '0', 'After', 'dM1');
add('simulink/Sources/Step', 'dM2', [30 285 60 315], 'Time', 'tM2', 'Before', '0', 'After', 'dM2');
add(TF, 'Valvula1', [110 80 200 120],  'Numerator', '1', 'Denominator', '[Tv 1]');
add(TF, 'Valvula2', [110 280 200 320], 'Numerator', '1', 'Denominator', '[Tv 1]');
add(SUM, 'SumaF', [300 190 320 210], 'Inputs', '|++', 'IconShape', 'round');
add(GAN, 'T1_T3o', [260 80 320 120],  'Gain', 'T1-T3o');
add(GAN, 'T2_T3o', [260 280 320 320], 'Gain', 'T2-T3o');
add(SUM, 'SumaQ', [380 290 400 310], 'Inputs', '++');
add(TF, 'Temperatura', [440 280 560 320], 'Numerator', '1', 'Denominator', '[V F3o]');
add('simulink/Signal Routing/Mux', 'MuxY', [620 215 625 275], 'Inputs', '2');
add('simulink/Sinks/To Workspace', 'ToYp', [660 230 730 260], 'VariableName', 'yp', 'SaveFormat', 'Array', 'MaxDataPoints', 'inf');
add('simulink/Sinks/Scope', 'Scope_F3_T3', [660 280 690 310]);

ln = @(a, b) linea(mdl, a, b);
nombre = @(h, n) set_param(h, 'Name', n);
nombre(ln('dM1/1', 'Valvula1/1'), 'M1');
nombre(ln('dM2/1', 'Valvula2/1'), 'M2');
nombre(ln('Valvula1/1', 'SumaF/1'), 'F1');  ln('Valvula1/1', 'T1_T3o/1');
nombre(ln('Valvula2/1', 'SumaF/2'), 'F2');  ln('Valvula2/1', 'T2_T3o/1');
ln('T1_T3o/1', 'SumaQ/1');  ln('T2_T3o/1', 'SumaQ/2');
ln('SumaQ/1', 'Temperatura/1');
nombre(ln('SumaF/1', 'MuxY/1'), 'F3');
nombre(ln('Temperatura/1', 'MuxY/2'), 'T3');
ln('MuxY/1', 'ToYp/1');  ln('MuxY/1', 'Scope_F3_T3/1');

% Valores por defecto: punto de operacion del inciso b)
mws = get_param(mdl, 'ModelWorkspace');
datos = {'Tv',0.5; 'V',4; 'F3o',2; 'T1',80; 'T2',20; 'T3o',60; ...
         'tM1',0; 'dM1',1; 'tM2',20; 'dM2',1};
for k = 1:size(datos,1), assignin(mws, datos{k,1}, datos{k,2}); end
save_system(mdl, archivo);
close_system(mdl, 0);
end

% -------------------------------------------------------------------------
function construir_planta_tanque(mdl, carpeta)
% Diagrama en bloques del tanque de mezcla (CP7.3 inciso a), en variaciones.
if bdIsLoaded(mdl), close_system(mdl, 0); end
archivo = fullfile(carpeta, [mdl '.slx']);
if exist(archivo, 'file'), delete(archivo); end
new_system(mdl);
set_param(mdl, 'Solver', 'ode45', 'RelTol', '1e-6', 'StopTime', '40', ...
    'Description', 'CP7.3 Planta del tanque de mezcla en variaciones (tiempo en minutos).');
TF  = 'simulink/Continuous/Transfer Fcn';
SUM = 'simulink/Math Operations/Sum';
GAN = 'simulink/Math Operations/Gain';
add = @(lib, nom, pos, varargin) add_block(lib, [mdl '/' nom], 'Position', pos, varargin{:});

add('simulink/Sources/Step', 'dM1', [30 85 60 115],  'Time', 'tM1', 'Before', '0', 'After', 'dM1');
add('simulink/Sources/Step', 'dM2', [30 285 60 315], 'Time', 'tM2', 'Before', '0', 'After', 'dM2');
add(TF, 'Valvula1', [110 80 200 120],  'Numerator', 'Kv', 'Denominator', '[Tv 1]');
add(TF, 'Valvula2', [110 280 200 320], 'Numerator', 'Kv', 'Denominator', '[Tv 1]');
add(SUM, 'SumaF', [280 190 300 210], 'Inputs', '|++', 'IconShape', 'round');
add(TF, 'Nivel', [340 180 440 220], 'Numerator', '1', 'Denominator', '[A c]');
add(GAN, 'T1_T3o', [260 80 320 120],  'Gain', 'T1-T3o');
add(GAN, 'T2_T3o', [260 280 320 320], 'Gain', 'T2-T3o');
add(SUM, 'SumaQ', [380 290 400 310], 'Inputs', '++');
add(TF, 'Temperatura', [440 280 560 320], 'Numerator', '1', 'Denominator', '[A*ho F3o]');
add('simulink/Signal Routing/Mux', 'MuxY', [620 215 625 275], 'Inputs', '2');
add('simulink/Sinks/To Workspace', 'ToYp', [660 230 730 260], 'VariableName', 'yp', 'SaveFormat', 'Array', 'MaxDataPoints', 'inf');
add('simulink/Sinks/Scope', 'Scope_H_T3', [660 280 690 310]);

ln = @(a, b) linea(mdl, a, b);
nombre = @(h, n) set_param(h, 'Name', n);
nombre(ln('dM1/1', 'Valvula1/1'), 'M1');
nombre(ln('dM2/1', 'Valvula2/1'), 'M2');
nombre(ln('Valvula1/1', 'SumaF/1'), 'F1');  ln('Valvula1/1', 'T1_T3o/1');
nombre(ln('Valvula2/1', 'SumaF/2'), 'F2');  ln('Valvula2/1', 'T2_T3o/1');
ln('SumaF/1', 'Nivel/1');
ln('T1_T3o/1', 'SumaQ/1');  ln('T2_T3o/1', 'SumaQ/2');
ln('SumaQ/1', 'Temperatura/1');
nombre(ln('Nivel/1', 'MuxY/1'), 'H');
nombre(ln('Temperatura/1', 'MuxY/2'), 'T3');
ln('MuxY/1', 'ToYp/1');  ln('MuxY/1', 'Scope_H_T3/1');

% Valores por defecto (CP7.3) en el Model Workspace -> el modelo corre solo
mws = get_param(mdl, 'ModelWorkspace');
datos = {'Kv',0.1; 'Tv',0.5; 'A',1; 'c',0.5; 'ho',1; 'F3o',1; 'T1',30; 'T2',60; ...
         'T3o',55; 'tM1',0; 'dM1',1; 'tM2',20; 'dM2',1};
for k = 1:size(datos,1), assignin(mws, datos{k,1}, datos{k,2}); end
save_system(mdl, archivo);
close_system(mdl, 0);
end

% -------------------------------------------------------------------------
function h = linea(mdl, a, b)
try
    h = add_line(mdl, a, b, 'autorouting', 'on');
catch
    h = add_line(mdl, a, b);
end
end

function valores_por_defecto(mdl)
% Caso trivial (plantas 1/(s+1), PI unitario) guardado en el Model
% Workspace para que el modelo compile aunque se abra sin correr un script.
% SIM_LAZO_MIMO sobrescribe estas variables antes de cada simulacion.
mws = get_param(mdl, 'ModelWorkspace');
d = {'P11n',1; 'P11d',[1 1]; 'P12n',1; 'P12d',[1 1]; 'P21n',1; 'P21d',[1 1]; ...
     'P22n',1; 'P22d',[1 1]; 'C1n',[1 1]; 'C1d',[1 0]; 'C2n',[1 1]; 'C2d',[1 0]; ...
     'D12n',1; 'D12d',1; 'D21n',1; 'D21d',1; 'kdes12',0; 'kdes21',0; 'kint',1; ...
     't_r1',0; 'A_r1',1; 't_r2',50; 'A_r2',1};
for k = 1:size(d,1), assignin(mws, d{k,1}, d{k,2}); end
end
