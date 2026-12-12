function R = comparar_real_sim()
% COMPARAR_REAL_SIM  Compara las pruebas reales de la ESP32 (datos\real_*.csv) con la simulacion en
% Simulink (Control_Sincronizacion.slx) usando las mismas ganancias que tenia el firmware.
% Guarda imagenes\13_real_vs_sim_*.png y devuelve una tabla de metricas.
raiz = fileparts(fileparts(mfilename('fullpath'))); d = fullfile(raiz, 'datos'); im = fullfile(raiz, 'imagenes');
mdl = 'Control_Sincronizacion'; if ~bdIsLoaded(mdl), load_system(fullfile(raiz, 'modelos', [mdl '.slx'])); end
ws = get_param(mdl, 'ModelWorkspace');
g = struct('M3vel', [9.321 0 0], 'M1vel', [6 28.3 0], 'M1pos', [8 0 0]);   % ganancias del firmware en las pruebas
for c = fieldnames(g)', ws.assignin(['Kp_' c{1}], g.(c{1})(1)); ws.assignin(['Ki_' c{1}], g.(c{1})(2)); ws.assignin(['Kd_' c{1}], g.(c{1})(3)); end
out = sim(mdl, 'StopTime', '3.5');
vel = @(c) [0; 0; (c(3:end) - c(1:end-2))/0.02*2*pi/44];
filas = {};
% ---- prueba 1: M1 velocidad ----
T = readtable(fullfile(d, 'real_prueba1_M1_velocidad.csv')); t = T.k*0.01; w = vel(T.c1);
s = out.M1vel_y; ts = s.Time; ws_ = squeeze(s.Data);
f = figura('M1 llave - velocidad: real vs Simulink', t, w, T.w1_ref, ts, ws_, 'rad/s', t, T.u1, out.M1vel_u);
exportgraphics(f, fullfile(im, '13_real_vs_sim_M1_velocidad.png'), 'Resolution', 110); close(f);
for seg = [0.3 1.8; 1.8 3.3]'
    kr = t > seg(1) + 0.5 & t < seg(2); ks = ts > seg(1) + 0.5 & ts < seg(2);
    filas(end+1, :) = {'M1 velocidad', mean(T.w1_ref(kr)), mean(w(kr)), mean(ws_(ks)), std(w(kr)), std(ws_(ks))}; %#ok<AGROW>
end
% ---- prueba 3: M3 velocidad ----
T = readtable(fullfile(d, 'real_prueba3_M3_velocidad.csv')); t = T.k*0.01; w = vel(T.c3);
s = out.M3vel_y; ts = s.Time; ws_ = squeeze(s.Data);
f = figura('M3 disco - velocidad: real (con el disco) vs Simulink (modelo sin carga)', t, w, T.w3_ref, ts, ws_, 'rad/s', t, T.u3, out.M3vel_u);
exportgraphics(f, fullfile(im, '13_real_vs_sim_M3_velocidad.png'), 'Resolution', 110); close(f);
for seg = [0.3 1.8; 1.8 3.3]'
    kr = t > seg(1) + 0.8 & t < seg(2); ks = ts > seg(1) + 0.8 & ts < seg(2);
    filas(end+1, :) = {'M3 velocidad', mean(T.w3_ref(kr)), mean(w(kr)), mean(ws_(ks)), std(w(kr)), std(ws_(ks))}; %#ok<AGROW>
end
% ---- prueba 4: cascada ----
T = readtable(fullfile(d, 'real_prueba4_M1_cascada.csv')); t = T.k*0.01; e = T.e_fase_rad*180/pi;
s = out.M1pos_e_fase; ts = s.Time; es = squeeze(s.Data)*180/pi;
f = figure('Visible', 'off', 'Position', [50 50 1000 420]);
plot(t, e, 'b', ts, es, 'r'); hold on; yline(8, 'g:'); yline(-8, 'g:'); grid on; ylim([-80 80]);
legend('real (ESP32)', 'Simulink', 'Location', 'best'); xlabel('t (s)'); ylabel('error de fase (grados)');
title('M1 llave - cascada siguiendo un disco virtual a 48 rad/s + salto de 60 grados: real vs Simulink');
exportgraphics(f, fullfile(im, '13_real_vs_sim_M1_cascada.png'), 'Resolution', 110); close(f);
kr = t > 1 & t < 2; ks = ts > 1 & ts < 2;
filas(end+1, :) = {'M1 cascada (rms de fase, grados)', 0, sqrt(mean(e(kr).^2)), sqrt(mean(es(ks).^2)), max(abs(e(kr))), max(abs(es(ks)))};
R = cell2table(filas, 'VariableNames', {'prueba', 'referencia', 'real', 'simulink', 'osc_real', 'osc_sim'});
writetable(R, fullfile(d, 'comparacion_real_vs_simulink.csv'));
end

function f = figura(tit, t, y, r, ts, ys, un, tu, u, us)
f = figure('Visible', 'off', 'Position', [50 50 1000 600]);
subplot(2,1,1); plot(t, r, 'k--', t, y, 'b', ts, ys, 'r'); grid on; ylabel(un); title(tit);
legend('referencia', 'real (ESP32)', 'Simulink', 'Location', 'best');
subplot(2,1,2); plot(tu, u, 'b', us.Time, squeeze(us.Data), 'r'); grid on; ylabel('duty'); xlabel('t (s)');
legend('real', 'Simulink', 'Location', 'best');
end
