function s = txt_controlador(C)
%TXT_CONTROLADOR  Describe un PI o un I en texto: 'PI: Kc=..., Ti=...' o 'I: Ki=...'.
[n, d] = tfdata(tf(C), 'v');
n = n(find(abs(n) > 0, 1):end);  d = d(find(abs(d) > 0, 1):end);
if numel(n) == 1                       % C = Ki/s
    s = sprintf('I:  Ki = %.4g', n/d(1));
else                                   % C = (a s + b)/(c s) = Kc (Ti s + 1)/(Ti s)
    Kc = n(1)/d(1);  Ki = n(2)/d(1);
    s = sprintf('PI: Kc = %.4g, Ti = %.4g (Ki = %.4g)', Kc, Kc/Ki, Ki);
end
end
