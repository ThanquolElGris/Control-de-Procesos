function graficar_caso(casos, etiquetas, estilos, ylabs, tunidad, titulo, archivo, ylims)
%GRAFICAR_CASO  Grafica y1 e y2 de uno o varios casos simulados.
%   casos: cell de structs devueltos por SIMULAR_CASO.
%   Si el caso trae la simulacion Simulink, se superpone con marcadores.
fig = figure('Color', 'w', 'Position', [100 100 560 520]);
try, theme(fig, 'light'); end   % MATLAB R2025a+/Online usa tema oscuro por defecto
for k = 1:2
    subplot(2,1,k); hold on; grid on; box on;
    for c = 1:numel(casos)
        plot(casos{c}.t, casos{c}.y(:,k), estilos{c}, 'LineWidth', 1.4, ...
             'DisplayName', etiquetas{c});
        if ~isempty(casos{c}.sl)
            idx = round(linspace(1, numel(casos{c}.sl.t), 40));
            plot(casos{c}.sl.t(idx), casos{c}.sl.y(idx,k), 'o', 'MarkerSize', 4, ...
                 'Color', [0.3 0.3 0.3], 'DisplayName', [etiquetas{c} ' (Simulink)']);
        end
    end
    plot(casos{1}.t, casos{1}.r(:,k), 'k:', 'LineWidth', 1, 'DisplayName', 'Referencia');
    ylabel(ylabs{k});
    if nargin >= 8 && ~isempty(ylims), ylim(ylims); end
    if k == 1, title(titulo); legend('Location', 'best'); end
end
xlabel(['Tiempo [' tunidad ']']);
if nargin >= 7 && ~isempty(archivo)
    print(fig, archivo, '-dpng', '-r150');
end
end
