function S = sintonia_ZN(G)
% SINTONIA_ZN  Ziegler-Nichols (segundo metodo, ganancia critica) sobre la planta lineal con retardo.
[Gm, ~, wcr] = margin(G);
S.metodo = 'Ziegler-Nichols'; S.Kcr = Gm; S.wcr = wcr; S.Pcr = 2*pi/wcr;
if isinf(Gm), error('La planta no llega a -180 grados: no hay Kcr.'); end
S.g = tabla_ZN(S.Kcr, S.Pcr);
end
