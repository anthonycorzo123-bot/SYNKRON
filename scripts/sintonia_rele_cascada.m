function S = sintonia_rele_cascada(P, L, d, T)
% Astrom-Hagglund en el lazo EXTERNO de la cascada: el rele conmuta la referencia de velocidad
% (w_ref = w_disco +- d) segun el signo del error de fase.
C = L.C; C.rele_ext = true; C.d = d; C.Kpp = 0; C.Kip = 0; C.Kdp = 0;
E = L.E_rele; E.T = T; R = sim_lazo(P, L.M, C, E);
k = R.t > T/2; e = R.ref(k) - R.y(k); t = R.t(k); em = mean(e);
a = (max(e) - min(e))/2; s = sign(e - em); cz = find(diff(s) > 0);
if numel(cz) < 3, error('El rele no oscila.'); end
Pcr = mean(diff(t(cz)));
S.metodo = 'Astrom-Hagglund (rele)'; S.d = d; S.a = a; S.Pcr = Pcr; S.Kcr = 4*d/(pi*a); S.g = tabla_ZN(S.Kcr, S.Pcr); S.R = R;
end
