function S = sint_AG(nombre, tipo)
% SINT_AG  Algoritmo genetico para un lazo y un tipo de controlador; agrega el resultado.
[P, Ls, raiz] = cargar_proyecto(); L = Ls.(nombre);
S = sintonia_AG(P, L, tipo, L.lb, L.ub, 1);
[F, info] = costo_lazo(P, L, S.gan);
arch = fullfile(raiz,'datos',['resultados_' nombre '.mat']); load(arch, 'Res');
Res = Res(~(strcmp({Res.metodo}, 'Algoritmo genetico') & strcmp({Res.tipo}, tipo)));
Res(end+1) = struct('metodo','Algoritmo genetico','tipo',tipo,'gan',S.gan,'F',F,'info',info);
save(arch, 'Res');
fprintf('%s AG %-3s: Kp=%.4g Ki=%.4g Kd=%.4g  F=%.4g  OS=%.1f%%  Ts=%.3f s  ess=%.3g  sat=%.0f%%  (%d gen, %d evals, %.0f s)\n', ...
    nombre, tipo, S.gan, F, info.OS, info.Ts, info.ess, 100*info.sat, S.gen, S.evals, S.tiempo);
end
