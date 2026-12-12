function m = metricas(t, y, r, t0, t1, banda_abs)
% METRICAS  Desempeno de un tramo [t0, t1) con referencia final r.
%   Sobrepaso (%), tiempo al 90 %, asentamiento (banda = max(5 %, banda_abs)), error final
%   (media del ultimo 20 % del tramo), oscilacion (desv. estandar del ultimo 20 %), IAE.
if nargin < 6, banda_abs = 0; end
k = t >= t0 & t < t1; tk = t(k) - t0; yk = y(k);
i0 = find(t >= t0, 1); if i0 > 1, y0 = y(i0-1); else, y0 = y(i0); end
dl = r - y0; if abs(dl) < eps, dl = eps; end
banda = max(0.05*abs(dl), banda_abs);
fin = tk >= 0.8*(t1 - t0);
m.final = mean(yk(fin)); m.ess = r - m.final; m.osc = std(yk(fin));
if dl > 0, m.OS = max(0, (max(yk) - r)/dl*100); else, m.OS = max(0, (r - min(yk))/(-dl)*100); end
i90 = find((yk - y0)/dl >= 0.9, 1); if isempty(i90), m.t90 = NaN; else, m.t90 = tk(i90); end
ib = find(abs(yk - r) > banda, 1, 'last');
if isempty(ib), m.Ts = 0; elseif ib >= numel(tk), m.Ts = NaN; else, m.Ts = tk(ib+1); end
m.IAE = trapz(tk, abs(r - yk));
end
