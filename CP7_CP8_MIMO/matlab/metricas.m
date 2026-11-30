function m = metricas(t, y, t2)
%METRICAS  Indices de desempeno para escalon en r1 (t=0) y en r2 (t=t2).
%   Mp1, Mp2 : sobrepaso [%] de y1 (en [0,t2)) y de y2 (en [t2,Tfin])
%   ts1, ts2 : tiempo de establecimiento al 2 %
%   acople21 : max |y2| mientras solo se excita r1
%   acople12 : max desviacion de y1 provocada por el escalon en r2
t = t(:); w1 = t < t2; w2 = t >= t2;
m.Mp1 = max(0, 100*(max(y(w1,1)) - 1));   % 0 si no supera la referencia
m.Mp2 = max(0, 100*(max(y(w2,2)) - 1));
m.ts1 = test(t(w1), y(w1,1));
m.ts2 = test(t(w2), y(w2,2));
m.acople21 = max(abs(y(w1,2)));
i2 = find(w2, 1);
m.acople12 = max(abs(y(w2,1) - y(i2,1)));
m.yfin = y(end, 1:2);
end

function ts = test(t, y)
fuera = find(abs(y - 1) > 0.02);
if isempty(fuera), ts = 0; else, ts = t(min(fuera(end)+1, numel(t))) - t(1); end
end
