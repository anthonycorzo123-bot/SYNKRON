%% PASO 3 - Validar los diagramas de bloques (Plantas_Motores.slx) contra los escalones medidos
raiz = fileparts(fileparts(mfilename('fullpath'))); mdl = 'Plantas_Motores';
load_system(fullfile(raiz,'modelos',[mdl '.slx']));
out = sim(mdl);
d = fullfile(raiz,'datos','ident_inicial');
arch = {'M1_FRENO_d200.csv','M2_FRENO_d210.csv','M3_FRENO_d210.csv'}; nombres = {'M1 llave','M2 avance','M3 disco'};
f = figure('Visible','off','Position',[100 100 1100 380]);
fid = fopen(fullfile(raiz,'datos','validacion_plantas_simulink.txt'),'w');
for q = 1:3
    X = readmatrix(fullfile(d, arch{q})); th = X(:,2)*2*pi/44; n = numel(th); t = X(:,1)/1000;
    w = nan(n,1); w(21:n-20) = (th(41:n)-th(1:n-40))/0.04; k = t <= 1.8;
    ts = out.(sprintf('w_M%d', q)); ws = interp1(ts.Time, squeeze(ts.Data), t(k));
    wk = w(k); g = ~isnan(wk) & ~isnan(ws); e = norm(ws(g) - wk(g))/norm(wk(g))*100;
    lin = sprintf('%s: error diagrama de bloques vs medicion (tramo encendido) = %.1f %%\n', nombres{q}, e); fprintf('%s', lin); fprintf(fid, '%s', lin);
    subplot(1,3,q); plot(t(k), w(k), 'k', t(k), ws, 'r', 'LineWidth', 1.2); grid on; xlabel('t (s)'); ylabel('\omega (rad/s)');
    title(sprintf('%s (error %.1f %%)', nombres{q}, e)); legend('Medido','Simulink','Location','southeast');
end
fclose(fid);
exportgraphics(f, fullfile(raiz,'imagenes','03_validacion_plantas_simulink.png'), 'Resolution', 120); close(f);
