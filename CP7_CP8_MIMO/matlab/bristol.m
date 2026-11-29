function L = bristol(K)
%BRISTOL  Arreglo de ganancias relativas (RGA) de Bristol.
%   L = BRISTOL(K) devuelve Lambda = K .* (inv(K)).'  siendo K = H(0) la
%   matriz de ganancias estaticas de la planta. Cada fila y cada columna
%   de Lambda suma 1.
L = K .* inv(K).';
end
