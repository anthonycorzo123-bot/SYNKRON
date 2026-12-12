function E = comparar_lazo(nombre)
% COMPARAR_LAZO  Compara los 4 metodos x 4 controladores de un lazo, elige y guarda la evidencia.
%   Regla de eleccion: menor F (promedio planta nominal + perturbada). Si un controlador con
%   menos terminos queda a menos del 5 % del mejor F, se prefiere el mas simple.
%   Salidas: datos\comparacion_<lazo>.csv, imagenes\05_comparacion_<lazo>.png,
%            imagenes\05_mejor_por_metodo_<lazo>.png y datos\eleccion.mat (eleccion.<lazo>).
[P, Ls, raiz] = cargar_proyecto(); L = Ls.(nombre);
load(fullfile(raiz,'datos',['resultados_' nombre '.mat']), 'Res');
metodos = {'Ziegler-Nichols','Astrom-Hagglund (rele)','Lugar de las raices','Algoritmo genetico'};
tipos = {'P','PI','PD','PID'}; nterm = [1 2 2 3];

% ---- tabla CSV ----
fid = fopen(fullfile(raiz,'datos',['comparacion_' nombre '.csv']), 'w');
fprintf(fid, 'metodo,tipo,Kp,Ki,Kd,F,F_nominal,F_perturbada,OS_pct,Ts_s,ess,sat_pct\n');
for r = 1:numel(Res)
    i = Res(r).info; if isfield(i,'F_esc'), fe = i.F_esc; else, fe = [NaN NaN]; end
    fprintf(fid, '%s,%s,%.5g,%.5g,%.5g,%.5g,%.5g,%.5g,%.3g,%.3g,%.4g,%.3g\n', Res(r).metodo, Res(r).tipo, ...
        Res(r).gan, Res(r).F, fe(1), fe(end), i.OS, i.Ts, i.ess, 100*i.sat);
end
fclose(fid);

% ---- eleccion ----
F = [Res.F]; F(~isfinite(F)) = 1e6; [Fmin, ib] = min(F); elegido = ib;
for r = 1:numel(Res)
    nr = nterm(strcmp(tipos, Res(r).tipo)); ne = nterm(strcmp(tipos, Res(elegido).tipo));
    if F(r) <= 1.05*Fmin && (nr < ne || (nr == ne && F(r) < F(elegido))), elegido = r; end
end
E = Res(elegido); E.Fmin = Fmin;
arch = fullfile(raiz,'datos','eleccion.mat');
if exist(arch,'file'), load(arch,'eleccion'); else, eleccion = struct(); end
eleccion.(nombre) = struct('metodo',E.metodo,'tipo',E.tipo,'gan',E.gan,'F',E.F);
save(arch, 'eleccion');
fprintf('%s: elegido %s %s  Kp=%.4g Ki=%.4g Kd=%.4g  F=%.4g (mejor F=%.4g)\n', nombre, E.metodo, E.tipo, E.gan, E.F, Fmin);

% ---- figura 1: barras de F (escala log) ----
Fm = nan(4,4);
for a = 1:4, for b = 1:4
    k = strcmp({Res.metodo}, metodos{a}) & strcmp({Res.tipo}, tipos{b});
    if any(k), Fm(a,b) = Res(find(k,1)).F; end
end, end
f = figure('Visible','off','Position',[100 100 900 420]);
bar(categorical(tipos, tipos), Fm'); set(gca,'YScale','log'); grid on
legend(metodos, 'Location','northoutside','Orientation','horizontal'); ylabel('F (menor es mejor)');
title(sprintf('%s - funcion de costo por metodo y controlador', L.titulo));
exportgraphics(f, fullfile(raiz,'imagenes',['05_comparacion_' nombre '.png']), 'Resolution', 120); close(f);

% ---- figura 2: mejor controlador de cada metodo, respuesta en el tiempo ----
f = figure('Visible','off','Position',[100 100 900 600]); col = lines(4);
ax1 = subplot(2,1,1); hold on; grid on; ax2 = subplot(2,1,2); hold on; grid on;
leg = {};
for a = 1:4
    k = find(strcmp({Res.metodo}, metodos{a})); if isempty(k), continue; end
    [~, j] = min(F(k)); r = k(j); [~, ~, R] = costo_lazo(P, L, Res(r).gan); if isempty(R), continue; end
    if isfield(L,'seguimiento') && L.seguimiento, yy = R.ref - R.y; else, yy = R.y; end
    plot(ax1, R.t, yy, 'Color', col(a,:)); plot(ax2, R.t, R.u, 'Color', col(a,:));
    leg{end+1} = sprintf('%s %s (F=%.3g)', metodos{a}, Res(r).tipo, Res(r).F); %#ok<AGROW>
end
if isfield(L,'seguimiento') && L.seguimiento
    ylabel(ax1, 'error de fase (rad)'); yline(ax1, L.banda, 'k:'); yline(ax1, -L.banda, 'k:');
else
    plot(ax1, R.t, R.ref, 'k--'); leg{end+1} = 'referencia'; ylabel(ax1, L.unidad);
end
legend(ax1, leg, 'Location','best'); title(ax1, sprintf('%s - mejor controlador de cada metodo (planta nominal)', L.titulo));
ylabel(ax2, 'duty (-255..255)'); xlabel(ax2, 't (s)');
exportgraphics(f, fullfile(raiz,'imagenes',['05_mejor_por_metodo_' nombre '.png']), 'Resolution', 120); close(f);
end
