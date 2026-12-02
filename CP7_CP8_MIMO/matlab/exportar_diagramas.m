function exportar_diagramas()
%EXPORTAR_DIAGRAMAS  Guarda una imagen PNG de cada modelo Simulink.
%   Crea los modelos si no existen, abre cada uno y lo imprime en
%   figuras/diagrama_<modelo>.png (por ejemplo, para pegarlos en el informe).
carpeta = fileparts(mfilename('fullpath'));
mdls = {'CP7_3_planta_tanque', 'CP7_3_lazo_MIMO', 'CP8_1_lazo_MIMO', ...
        'CP8_2_planta_tanque', 'CP8_2_lazo_MIMO'};
if ~exist(fullfile(carpeta, [mdls{end} '.slx']), 'file'), construir_modelos; end
figdir = fullfile(carpeta, 'figuras');
if ~exist(figdir, 'dir'), mkdir(figdir); end
for k = 1:numel(mdls)
    open_system(fullfile(carpeta, mdls{k}));
    archivo = fullfile(figdir, ['diagrama_' mdls{k} '.png']);
    try
        print(['-s' mdls{k}], '-dpng', '-r200', archivo);   % imprime el diagrama
    catch
        saveas(get_param(mdls{k}, 'Handle'), archivo);      % alternativa
    end
    fprintf('Guardado: %s\n', archivo);
end
end
