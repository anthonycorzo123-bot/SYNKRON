function T = simular_metodos_simulink(lazo)
% SIMULAR_METODOS_SIMULINK  Simula en Simulink (Control_Sincronizacion.slx) las ganancias de los
% 4 metodos (ZN, Astrom-Hagglund, LGR, AG) x 4 controladores (P, PI, PD, PID) de un lazo.
%   lazo: 'M3_vel' | 'M1_vel' | 'M1_pos' | 'M2_pos'
% Guarda: imagenes\11_simulink_<lazo>_<metodo>.png, imagenes\11_simulink_<lazo>_mejores.png
%         datos\simulink_<lazo>.csv (metricas de cada simulacion + F del script de sintonia)
raiz = fileparts(fileparts(mfilename('fullpath')));
mdl = 'Control_Sincronizacion';
if ~bdIsLoaded(mdl), load_system(fullfile(raiz, 'modelos', [mdl '.slx'])); end
ws = get_param(mdl, 'ModelWorkspace');
load(fullfile(raiz, 'datos', ['resultados_' lazo '.mat']), 'Res');
load(fullfile(raiz, 'datos', 'eleccion.mat'), 'eleccion');
v = strrep(lazo, '_', '');                 % nombre de las variables: M3vel, M1vel, M1pos, M2pos
metodos = {'Ziegler-Nichols', 'Astrom-Hagglund (rele)', 'Lugar de las raices', 'Algoritmo genetico'};
corto = {'ZN', 'Astrom', 'LGR', 'AG'};
tipos = {'P', 'PI', 'PD', 'PID'};
switch lazo
    case 'M3_vel', yN = 'M3vel_y'; rN = 'M3vel_rt'; esc = 1; un = 'rad/s'; banda = 14.3; suav = 5; tit = 'M3 disco - velocidad';
    case 'M1_vel', yN = 'M1vel_y'; rN = 'M1vel_rt'; esc = 1; un = 'rad/s'; banda = 7.2;  suav = 3; tit = 'M1 llave - velocidad (lazo interno)';
    case 'M2_pos', yN = 'M2pos_x_mm'; rN = 'M2pos_r_mm'; esc = 1; un = 'mm'; banda = 1.5*2*pi/44*24; suav = 1; tit = 'M2 cremallera - posicion';
    case 'M1_pos', yN = 'M1pos_e_fase'; rN = 'M1pos_theta_ref'; esc = 180/pi; un = 'grados'; banda = 8; suav = 1; tit = 'M1 llave - fase (cascada)';
end
g0 = [ws.getVariable(['Kp_' v]) ws.getVariable(['Ki_' v]) ws.getVariable(['Kd_' v])];
if strcmp(lazo, 'M1_pos')     % el lazo externo se sintonizo con el interno elegido por el AG
    gi0 = [ws.getVariable('Kp_M1vel') ws.getVariable('Ki_M1vel') ws.getVariable('Kd_M1vel')];
    asignar(ws, 'M1vel', eleccion.M1_vel.gan);
end
filas = {}; curvas = struct();
for a = 1:4
    f = figure('Visible', 'off', 'Position', [50 50 1100 700]);
    tl = tiledlayout(f, 2, 2, 'TileSpacing', 'compact');
    title(tl, sprintf('%s - %s (Simulink)', tit, metodos{a}), 'FontWeight', 'bold');
    for b = 1:4
        k = find(strcmp({Res.metodo}, metodos{a}) & strcmp({Res.tipo}, tipos{b}), 1);
        ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
        if isempty(k) || any(isnan(Res(k).gan))
            title(ax, sprintf('%s: no se puede calcular', tipos{b})); continue
        end
        gan = Res(k).gan; asignar(ws, v, gan);
        try
            out = sim(mdl, 'StopTime', '3.5');
            ys = out.(yN); rs = out.(rN); t = ys.Time; y = squeeze(ys.Data)*esc; r = squeeze(rs.Data)*esc;
            m = medir(lazo, t, y, r, banda, suav);
        catch err
            t = []; y = []; r = []; m = struct('estable', false, 'OS', NaN, 'Ts', NaN, 'ess', NaN, 'IAE', NaN, 'extra', NaN);
            warning('%s %s %s: %s', lazo, corto{a}, tipos{b}, err.message);
        end
        if ~isempty(t)
            if strcmp(lazo, 'M1_pos')
                plot(ax, t, y, 'b'); yline(ax, 8, 'g:'); yline(ax, -8, 'g:'); ylim(ax, [-90 90]); ylabel(ax, 'error de fase (grados)');
            else
                plot(ax, t, r, 'k--', t, y, 'b'); ylabel(ax, un);
                lim = [min(r) max(r)]; d = diff(lim); ylim(ax, [lim(1) - 0.3*d - 1, lim(2) + 0.6*d + 1]);
            end
        end
        xlabel(ax, 't (s)');
        title(ax, sprintf('%s  Kp=%.3g Ki=%.3g Kd=%.3g', tipos{b}, gan), 'FontSize', 9);
        if ~m.estable, text(ax, 0.1, 0.85, 'INESTABLE / no sigue', 'Units', 'normalized', 'Color', 'r', 'FontWeight', 'bold'); end
        filas(end+1, :) = {corto{a}, tipos{b}, gan(1), gan(2), gan(3), m.OS, m.Ts, m.ess, m.IAE, m.extra, m.estable, Res(k).F}; %#ok<AGROW>
        curvas.(sprintf('%s_%s', corto{a}, tipos{b})) = struct('t', t, 'y', y, 'r', r);
    end
    exportgraphics(f, fullfile(raiz, 'imagenes', sprintf('11_simulink_%s_%s.png', lazo, corto{a})), 'Resolution', 110); close(f);
end
asignar(ws, v, g0);
if strcmp(lazo, 'M1_pos'), asignar(ws, 'M1vel', gi0); end
T = cell2table(filas, 'VariableNames', {'metodo', 'tipo', 'Kp', 'Ki', 'Kd', 'OS_pct', 'Ts_s', 'ess', 'IAE', 'extra', 'estable', 'F_script'});
writetable(T, fullfile(raiz, 'datos', sprintf('simulink_%s.csv', lazo)));
% mejor controlador de cada metodo (menor F del script) en una sola figura
f = figure('Visible', 'off', 'Position', [50 50 1000 450]); hold on; grid on; leg = {};
for a = 1:4
    s = T(strcmp(T.metodo, corto{a}), :); if isempty(s), continue; end
    [~, i] = min(s.F_script); c = curvas.(sprintf('%s_%s', corto{a}, s.tipo{i}));
    if isempty(c.t), continue; end
    plot(c.t, c.y, 'LineWidth', 1.1); leg{end+1} = sprintf('%s %s', corto{a}, s.tipo{i}); %#ok<AGROW>
end
if strcmp(lazo, 'M1_pos'), ylabel('error de fase (grados)'); ylim([-90 90]);
else, plot(c.t, c.r, 'k--'); leg{end+1} = 'referencia'; ylabel(un); end
legend(leg, 'Location', 'best'); xlabel('t (s)'); title(sprintf('%s - mejor controlador de cada metodo (Simulink)', tit));
exportgraphics(f, fullfile(raiz, 'imagenes', sprintf('11_simulink_%s_mejores.png', lazo)), 'Resolution', 110); close(f);
end

function asignar(ws, v, g)
ws.assignin(['Kp_' v], g(1)); ws.assignin(['Ki_' v], g(2)); ws.assignin(['Kd_' v], g(3));
end

function m = medir(lazo, t, y, r, banda, suav)
m = struct('estable', true, 'OS', NaN, 'Ts', NaN, 'ess', NaN, 'IAE', NaN, 'extra', NaN);
if any(~isfinite(y)) || max(abs(y)) > 50*max(abs(r)) + 100, m.estable = false; return; end
if strcmp(lazo, 'M1_pos')                 % y = error de fase en grados
    k1 = t > 1.0 & t < 2.0; m.ess = sqrt(mean(y(k1).^2));            % rms en seguimiento
    m.OS = max(abs(y(t > 2.0)));                                      % pico tras el salto de 60
    i = find(t > 2.05 & abs(y) < 8, 1); if ~isempty(i), m.Ts = t(i) - 2.0; end
    m.IAE = trapz(t(t > 1), abs(y(t > 1))); m.extra = sqrt(mean(y(t > 2.5).^2));
    if m.ess > 45, m.estable = false; end
    return
end
if suav > 1, ys = movmean(y, suav); else, ys = y; end
seg = [0.3 1.8; 1.8 3.3]; OS = zeros(1,2); Ts = zeros(1,2); es = zeros(1,2);
for s = 1:2
    k = t >= seg(s,1) & t < seg(s,2); tk = t(k); yk = ys(k); rk = r(k); rf = rk(end);
    r0 = r(find(t < seg(s,1), 1, 'last')); paso = rf - r0;
    OS(s) = max(0, max((yk - rf)*sign(paso)))/abs(paso)*100;
    fuera = find(abs(yk - rf) > max(banda, 0.05*abs(paso)), 1, 'last');
    if isempty(fuera), Ts(s) = 0; elseif fuera == numel(yk), Ts(s) = NaN; else, Ts(s) = tk(fuera + 1) - seg(s,1); end
    es(s) = abs(mean(yk(tk > seg(s,2) - 0.3)) - rf);
end
m.OS = max(OS); m.Ts = max(Ts); m.ess = max(es); m.IAE = trapz(t, abs(r - y)); m.extra = OS(2);
if any(isnan(Ts)) && max(es) > 3*banda, m.estable = false; end
end
