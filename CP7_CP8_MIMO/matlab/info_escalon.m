function S = info_escalon(T, tfin)
%INFO_ESCALON  Sobrepaso [%] y tiempo de establecimiento (2 %) de T(s) ante un escalon.
%   (Equivalente simple a stepinfo, que no existe en Octave.)
if nargin < 2, tfin = 20; end
t = linspace(0, tfin, 20001)';
y = step(T, t);
yf = dcgain(T);
S.Overshoot = max(0, 100*(max(y) - yf)/yf);
k = find(abs(y - yf) > 0.02*abs(yf), 1, 'last');
if isempty(k), S.SettlingTime = 0; else, S.SettlingTime = t(min(k+1, numel(t))); end
end
