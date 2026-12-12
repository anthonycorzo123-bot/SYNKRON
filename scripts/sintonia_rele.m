function S = sintonia_rele(P, L, d, T)
% SINTONIA_RELE  Astrom-Hagglund: realimentacion con rele en el LAZO REAL simulado
% (planta no lineal + encoder cuantizado + retardo), como se haria en el motor.
%   d: amplitud del rele (duty). El rele se centra en u0 = duty de equilibrio en el punto de operacion.
%   Kcr = 4 d / (pi a),  Pcr = periodo de la oscilacion.
M = L.M; C = struct('lazo','rele','var',L.var,'d',d,'u0',L.u0);
E = L.E_rele; E.T = T;
R = sim_lazo(P, M, C, E);
k = R.t > T/2; y = R.y(k); t = R.t(k); ym = mean(y);
a = (max(y) - min(y))/2;
s = sign(y - ym); cz = find(diff(s) > 0);           % cruces ascendentes
if numel(cz) < 3, error('El rele no oscila: suba d.'); end
Pcr = mean(diff(t(cz)));
S.metodo = 'Astrom-Hagglund (rele)'; S.d = d; S.u0 = L.u0; S.a = a; S.Pcr = Pcr; S.Kcr = 4*d/(pi*a);
S.g = tabla_ZN(S.Kcr, S.Pcr); S.R = R;
end
