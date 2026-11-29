function imprimir_metricas(nombre, m)
%IMPRIMIR_METRICAS  Muestra en consola los indices calculados por METRICAS.
fprintf('%-38s Mp1=%7.2f%%  Mp2=%7.2f%%  ts1=%6.2f  ts2=%6.2f  |y2|max(r1)=%7.3f  |dy1|max(r2)=%7.3f  y(fin)=[%g %g]\n', ...
    nombre, m.Mp1, m.Mp2, m.ts1, m.ts2, m.acople21, m.acople12, m.yfin(1), m.yfin(2));
end
