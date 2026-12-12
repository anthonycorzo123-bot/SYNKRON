%% PASO 2 - Validar el simulador del lazo real con los controles PI ya probados en los motores
% Compara medicion vs simulacion para M1 (7-nov), M2 (20 kHz) y M3. Genera imagenes\02_validacion_*.png
raiz = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(raiz,'scripts'));
P = plantas_motores(); load(fullfile(raiz,'datos','ripple_M3.mat'), 'ripple_M3'); P.M3.ripple = ripple_M3;
d = fullfile(raiz,'datos','ident_inicial');
casos = { 'M1', 'M1_control_PI_v3.csv', 1.74, 7.3,  [150 250 100], [366 52], false;
          'M2', 'M2_control_PI_20kHz.csv', 0.9, 2.0, [200 400 250], [729 268], false;
          'M3', 'M3_control_PI.csv', 2.2, 19.5, [60 100 45], [167 52], true };
fid = fopen(fullfile(raiz,'datos','validacion_simulador.txt'),'w');
for c = 1:size(casos,1)
    X = readmatrix(fullfile(d, casos{c,2})); tm = X(:,1)/1000; wm = X(:,3)/10;
    M = P.(casos{c,1}); M.ff = casos{c,6}; rf = casos{c,5};
    C = struct('lazo','vel','Kp',casos{c,3},'Ki',casos{c,4});
    E = struct('T', 4.5, 'ref', @(t) (t>=0.3&t<1.5)*rf(1) + (t>=1.5&t<2.7)*rf(2) + (t>=2.7&t<3.9)*rf(3), 'ripple', casos{c,7});
    R = sim_lazo(P, M, C, E);
    n = min(numel(tm), numel(R.t)); e = norm(R.y(1:n) - wm(1:n))/norm(wm(1:n))*100;
    lin = sprintf('%s: Kp=%.2f Ki=%.2f  error simulacion vs medicion = %.1f %%\n', M.nombre, casos{c,3}, casos{c,4}, e);
    fprintf('%s', lin); fprintf(fid, '%s', lin);
    f = figure('Visible','off','Position',[100 100 900 600]);
    subplot(2,1,1); plot(tm, X(:,2), 'k--', tm, wm, 'b', R.t, R.y, 'r', 'LineWidth', 1.3); grid on; ylabel('\omega (rad/s)');
    legend('Referencia','Medido (motor real)','Simulado','Location','best'); title(sprintf('%s - validacion del simulador (error %.1f %%)', M.nombre, e));
    subplot(2,1,2); plot(tm, X(:,4), 'b', R.t, R.u, 'r', 'LineWidth', 1.1); grid on; ylabel('Duty'); xlabel('t (s)'); legend('Medido','Simulado','Location','best');
    exportgraphics(f, fullfile(raiz,'imagenes',sprintf('02_validacion_%s.png', casos{c,1})), 'Resolution', 120); close(f);
end
fclose(fid);
