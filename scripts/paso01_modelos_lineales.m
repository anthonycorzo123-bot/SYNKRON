%% PASO 1 - Modelos lineales de los 3 motores y ajuste del punto duro del disco
% Genera: datos\modelos_lineales.txt, datos\ripple_M3.mat, imagenes\01_ripple_M3.png
raiz = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(raiz,'scripts'));
P = plantas_motores();

fid = fopen(fullfile(raiz,'datos','modelos_lineales.txt'),'w');
for m = {'M1','M2','M3'}
    M = P.(m{1}); [num, den] = tfdata(M.Gw, 'v'); p = pole(M.Gw);
    lin = sprintf(['%s (%s): W(s)/U(s) = %.4g / (%.4g s^2 + %.4g s + %.4g) * exp(-%.3f s)\n' ...
        '   ganancia %.3f (rad/s)/duty, tau %.3f s, polos %s\n'], M.nombre, M.driver, num(end), den, P.theta, M.Kg, M.tau, mat2str(p',4));
    fprintf('%s', lin); fprintf(fid, '%s', lin);
end
fclose(fid);

% --- Ajuste de la amplitud del punto duro de M3 con los escalones medidos ---
d = fullfile(raiz,'datos','ident_inicial'); duties = [150 180 210 255];
osc_med = zeros(1,4);
for j = 1:4
    X = readmatrix(fullfile(d, sprintf('M3_FRENO_d%d.csv', duties(j))));
    th = X(:,2)*2*pi/44; n = numel(th); w = nan(n,1); w(3:n) = (th(3:n)-th(1:n-2))/0.002;
    w = movmean(w, 20, 'omitnan'); k = (1:n)' > 1200 & (1:n)' <= 1800; osc_med(j) = std(w(k));
end
rips = 0:0.05:0.6; err = zeros(size(rips)); C.lazo = 'abierto';
for q = 1:numel(rips)
    M3 = P.M3; M3.ripple = rips(q); o = zeros(1,4);
    for j = 1:4
        E = struct('T', 1.8, 'ref', @(t) duties(j)*(t >= 0.3), 'ripple', true);
        R = sim_lazo(P, M3, C, E); k = R.t > 1.2; o(j) = std(R.y(k));
    end
    err(q) = sum((o - osc_med).^2);
end
[~, ib] = min(err); ripple_M3 = rips(ib);
fprintf('Punto duro M3: oscilacion medida %s rad/s -> ripple = %.2f (variacion de la friccion por vuelta)\n', mat2str(round(osc_med,1)), ripple_M3);
save(fullfile(raiz,'datos','ripple_M3.mat'), 'ripple_M3', 'osc_med', 'rips', 'err');
f = figure('Visible','off'); plot(rips, err, 'o-', 'LineWidth', 1.5); grid on; xlabel('Amplitud del punto duro (fraccion de Tf)'); ylabel('Error de oscilacion^2');
title(sprintf('M3: ajuste del punto duro del disco -> %.2f', ripple_M3)); exportgraphics(f, fullfile(raiz,'imagenes','01_ripple_M3.png'), 'Resolution', 120); close(f);
