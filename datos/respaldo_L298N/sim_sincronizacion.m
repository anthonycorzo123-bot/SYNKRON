function S = sim_sincronizacion(caso, w3, corr_medio, G, graficar)
% SIM_SINCRONIZACION  Paso 6: los 3 motores juntos con los controladores elegidos, como en la ESP32.
%   M3 (disco): lazo de velocidad. El disco gira a -0.48*theta_M3 (con el punto duro por vuelta).
%   M1 (llave): cascada fase -> velocidad. Referencia: theta_llave = theta_disco(medido) + desfase.
%   M2 (avance): posicion. Maquina de estados:
%       RETRAIDO -> (|error de fase| < tol_in durante t_ok) -> INSERTANDO -> INSERTADO
%       si |error de fase| > tol_out en cualquier momento con el carro adelante -> RETRAYENDO
%   caso: 'nominal' (por defecto) o 'perturbado' (friccion +25 %, fuente -5 % en los 3 motores).
%   Guarda datos\sincronizacion_<caso>.mat/.csv e imagenes\06_sincronizacion_<caso>.png.
if nargin < 1, caso = 'nominal'; end
if nargin < 2, w3 = -100; end
if nargin < 3, corr_medio = true; end   % correccion de media cuenta en el angulo medido      % velocidad de M3 (rad/s de motor); disco = -0.48*w3
[P, ~, raiz] = cargar_proyecto(); load(fullfile(raiz,'datos','eleccion.mat'), 'eleccion');
g3 = eleccion.M3_vel.gan; g1 = eleccion.M1_vel.gan; g1p = eleccion.M1_pos.gan; g2 = eleccion.M2_pos.gan;
if nargin >= 4 && ~isempty(G)   % ganancias de prueba (opcional): G.g1, G.g1p
    if isfield(G,'g1'), g1 = G.g1; end
    if isfield(G,'g1p'), g1p = G.g1p; end
end
if nargin < 5, graficar = true; end

% ---------- escenario ----------
T = 6; Ts = P.Ts; N = round(T/Ts); h = 2e-4; nsub = round(Ts/h);
w3ref = @(t) w3*(t >= 0.2 & t < 3.8) + 0.7*w3*(t >= 3.8);   % M3 a w3 y luego a 0,7*w3
fase = 2.0;                % desfase inicial llave-disco (rad) que M1 tiene que corregir
t_sinc = 0.6;              % la llave empieza a seguir al disco
tol_in = 4*pi/180; tol_out = 8*pi/180; t_ok = 0.3;     % tolerancias (Fusion: holgura de la ranura ~ +-5 grados)
simetria = 2;              % la llave entra cada 180 grados (ranura rectangular pasante)
k_sim = NaN;               % posicion de entrada elegida al empezar la sincronizacion
tau_e = 0.05; ef_f = NaN;  % error de fase filtrado (50 ms): promedia la cuantizacion del encoder (8,2 grados en M1)
gap = 8;                   % mm entre la punta de la llave y el disco con el carro en 0 ('h' se hace con 8 mm de luz)
x_in = (gap + 12)/P.M2.r_mm; x_out = 0;                % adentro: llave 12 mm dentro del disco; afuera: 8 mm de luz
t_retiro = 3.3;            % fin de la prueba de insercion: se retira antes del cambio de velocidad
fT = 1; fV = 1; if strcmp(caso,'perturbado'), fT = 1.25; fV = 0.95; end

Ms = {P.M1, P.M2, P.M3};
Jx = [0, P.M2.J_carro, 0]; Tfx = [0, P.M2.Tf_carro, 0];
for m = 1:3
    Ms{m}.Vs = Ms{m}.Vs*fV; Tfx(m) = fT*Tfx(m) + (fT - 1)*Ms{m}.Tf;
end
% estado fisico [i w th] y del encoder/controlador
X = zeros(3,3); X(1,3) = 0; cnt = zeros(3,3);           % cnt(m,:) = [c(k-2) c(k-1) c(k)]
I = zeros(3,1); Dm = zeros(3,2);                         % integradores; [e_prev dfilt] por lazo
Ip = 0; dref_f = 0; estado = 'RETRAIDO'; t_dentro = 0; inserciones = 0; abortos = 0;
reg = zeros(N, 19);

for k = 1:N
    t = (k-1)*Ts;
    % ---- encoders ----
    for m = 1:3
        c = floor(X(m,3)/(2*pi)*P.CPR); cnt(m,:) = [cnt(m,2) cnt(m,3) c];
    end
    w_est = (cnt(:,3) - cnt(:,1))/(2*Ts)*2*pi/P.CPR; th_est = cnt(:,3)*2*pi/P.CPR;
    if corr_medio   % con el conteo c el angulo real esta entre c y c+1 cuentas: se usa el centro (c + 0,5)
        th_est([1 3]) = th_est([1 3]) + 0.5*2*pi/P.CPR;   % quita un sesgo de 6 grados en el error de fase
    end
    th_disco = P.M3.relacion*th_est(3); w_disco = P.M3.relacion*w_est(3);
    % ---- M3: velocidad ----
    r3 = w3ref(t); [u3, I(3), Dm(3,:)] = pid_vel(P, Ms{3}, g3, r3, w_est(3), I(3), Dm(3,:), true);
    % ---- M1: cascada (fase) ----
    dref_f = dref_f + Ts/0.03*(w_disco - dref_f);           % derivada del disco filtrada (30 ms)
    if t >= t_sinc
        if isnan(k_sim), k_sim = round((th_est(1) - th_disco - fase)/(2*pi/simetria)); end   % entrada mas cercana
        th1ref = th_disco + fase + k_sim*2*pi/simetria; e_f = th1ref - th_est(1);
        Ip_n = Ip + g1p(2)*e_f*Ts;
        w1ref = dref_f + g1p(1)*e_f + Ip_n; Ip = Ip_n;
        [u1, I(1), Dm(1,:)] = pid_vel(P, Ms{1}, g1, w1ref, w_est(1), I(1), Dm(1,:), false);
    else
        th1ref = NaN; e_f = NaN; w1ref = 0; u1 = 0;
    end
    if isnan(e_f), ef_f = NaN; elseif isnan(ef_f), ef_f = e_f; else, ef_f = ef_f + Ts/tau_e*(e_f - ef_f); end
    if isnan(k_sim), e_real = NaN; else, e_real = P.M3.relacion*X(3,3) + fase + k_sim*2*pi/simetria - X(1,3); end
    % ---- M2: maquina de estados + posicion ----
    ok = ~isnan(ef_f) && abs(ef_f) < tol_in;
    switch estado
        case 'RETRAIDO'
            if ok, t_dentro = t_dentro + Ts; else, t_dentro = 0; end
            if t_dentro >= t_ok && t < t_retiro, estado = 'INSERTANDO'; inserciones = inserciones + 1; end
        case {'INSERTANDO','INSERTADO'}
            if isnan(ef_f) || abs(ef_f) > tol_out, estado = 'RETRAYENDO'; abortos = abortos + 1;
            elseif t >= t_retiro, estado = 'RETRAYENDO';
            elseif abs(th_est(2) - x_in) < 2*pi/P.CPR, estado = 'INSERTADO'; end
        case 'RETRAYENDO'
            if abs(th_est(2) - x_out) < 2*pi/P.CPR, estado = 'RETRAIDO'; t_dentro = 0; end
    end
    if any(strcmp(estado, {'INSERTANDO','INSERTADO'})), x2ref = x_in; else, x2ref = x_out; end
    x2ref = min(max(x2ref, P.M2.carrera(1)/P.M2.r_mm), P.M2.carrera(2)/P.M2.r_mm);
    [u2, I(2), Dm(2,:)] = pid_pos(P, g2, x2ref, th_est(2), I(2), Dm(2,:));
    % ---- drivers + plantas ----
    U = [u1 u2 u3];
    for m = 1:3
        X(m,:) = planta(P, Ms{m}, X(m,:), U(m), Jx(m), Tfx(m), m == 3, h, nsub);
    end
    est_num = find(strcmp(estado, {'RETRAIDO','INSERTANDO','INSERTADO','RETRAYENDO'}));
    reg(k,:) = [t r3 w_est(3) X(3,2) th_disco w1ref w_est(1) th1ref th_est(1) e_f ...
                x2ref*P.M2.r_mm th_est(2)*P.M2.r_mm est_num u1 u2 u3 ef_f e_real X(2,3)*P.M2.r_mm];
end

% ---------- resultados ----------
nom = {'t','w3_ref','w3_med','w3_real','th_disco','w1_ref','w1_med','th1_ref','th1_med','e_fase', ...
       'x2_ref_mm','x2_med_mm','estado','u1','u2','u3','e_fase_filtrado','e_fase_real','x2_real_mm'};
D = array2table(reg, 'VariableNames', nom);
ef = D.e_fase; tt = D.t;
i_sinc = find(abs(ef) < tol_in & tt > t_sinc, 1); S.t_sincronia = tt(i_sinc) - t_sinc;
dentro = D.estado == 3; S.e_max_insertado_grados = max(abs(ef(dentro)))*180/pi;
S.e_rms_seguimiento_grados = sqrt(mean(ef(tt > 1.5 & tt < 3.3).^2))*180/pi;
i_ins = find(D.estado == 3, 1); if isempty(i_ins), S.t_insertado = NaN; else, S.t_insertado = tt(i_ins); end
llave_dentro = D.x2_real_mm > gap;                 % la punta ya entro al disco
if any(llave_dentro), S.e_real_max_dentro_grados = max(abs(D.e_fase_real(llave_dentro)))*180/pi; else, S.e_real_max_dentro_grados = NaN; end
S.choque = S.e_real_max_dentro_grados > 5;
kk = tt > 1.5 & tt < 3.3; S.e_real_rms_grados = sqrt(mean(D.e_fase_real(kk).^2))*180/pi; S.e_real_pico_grados = max(abs(D.e_fase_real(kk)))*180/pi;        % holgura de la ranura ~ +-5 grados
S.w3 = w3;
S.inserciones = inserciones; S.abortos = abortos; S.x2_max_mm = max(D.x2_med_mm);
S.caso = caso; S.D = D;
nombre = sprintf('%s_w%d', caso, abs(round(w3)));
if ~graficar, return; end
save(fullfile(raiz,'datos',['sincronizacion_' nombre '.mat']), 'S');
writetable(D, fullfile(raiz,'datos',['sincronizacion_' nombre '.csv']));
fprintf('[%s] sincronia %.2f s | insertado t=%.2f s | rms seguimiento %.1f gr | error REAL max con la llave dentro %.1f gr (choque: %d) | inserciones %d, abortos %d | carro max %.1f mm\n', ...
    nombre, S.t_sincronia, S.t_insertado, S.e_rms_seguimiento_grados, S.e_real_max_dentro_grados, S.choque, S.inserciones, S.abortos, S.x2_max_mm);

f = figure('Visible','off','Position',[50 50 1000 900]);
subplot(4,1,1); plot(tt, D.w3_ref, 'k--', tt, D.w3_med, tt, D.w3_real); grid on; ylabel('M3 (rad/s)');
legend('ref','medida (encoder)','real','Location','best'); title(sprintf('Sincronizacion de los 3 motores (%s, M3 a %d rad/s)', caso, round(w3)));
subplot(4,1,2); plot(tt, ef*180/pi, 'Color', [0.7 0.7 0.9]); hold on; plot(tt, D.e_fase_filtrado*180/pi, 'b', tt, D.e_fase_real*180/pi, 'k'); xlim([0 T]); hold on; yline(tol_in*180/pi,'g:'); yline(-tol_in*180/pi,'g:');
yline(tol_out*180/pi,'r:'); yline(-tol_out*180/pi,'r:'); grid on; ylim([-60 60]); ylabel('error de fase (grados)');
ylim([-30 30]); legend('medido (encoder)','medido filtrado','real','tolerancia de insercion','','tolerancia de retiro','Location','best');
subplot(4,1,3); plot(tt, D.x2_ref_mm, 'k--', tt, D.x2_med_mm); hold on;
yyaxis right; stairs(tt, D.estado); ylim([0.5 4.5]); yticks(1:4); yticklabels({'retraido','insertando','insertado','retrayendo'});
yyaxis left; grid on; ylim([-3 30]); yline(gap,'k:'); ylabel('carro M2 (mm)');
subplot(4,1,4); plot(tt, D.u1, tt, D.u2, tt, D.u3); grid on; ylabel('duty'); xlabel('t (s)'); legend('M1','M2','M3','Location','best');
exportgraphics(f, fullfile(raiz,'imagenes',['06_sincronizacion_' nombre '.png']), 'Resolution', 120); close(f);
end

% ===================== funciones locales (iguales a sim_lazo) =====================
function [u, I, Dm] = pid_vel(P, M, g, wr, w, I, Dm, cero_para)
e = wr - w; d = (e - Dm(1))/P.Ts; Dm(2) = Dm(2) + P.Ts*100*(d - Dm(2)); Dm(1) = e;
uff = 0; if abs(wr) > 1, uff = sign(wr)*(abs(wr) + M.ff(2))/M.ff(1)*255; end
In = I + g(2)*e*P.Ts; u = uff + g(1)*e + In + g(3)*Dm(2);
if abs(u) < P.umax, I = In; end
if cero_para && wr == 0, u = 0; I = 0; end
u = max(-P.umax, min(P.umax, u));
end

function [u, I, Dm] = pid_pos(P, g, xr, x, I, Dm)
e = xr - x; if abs(e) <= 2*pi/P.CPR + 1e-9, e = 0; end   % zona muerta de +-1 cuenta (igual que en la sintonia)
d = (e - Dm(1))/P.Ts; Dm(2) = Dm(2) + P.Ts*100*(d - Dm(2)); Dm(1) = e;
In = I + g(2)*e*P.Ts; u = g(1)*e + In + g(3)*Dm(2);
if abs(u) < P.umax, I = In; end
u = max(-P.umax, min(P.umax, u));
end

function x = planta(P, M, x, u, Jx, Tfx, conRizado, h, nsub)
i = x(1); w = x(2); th = x(3); D = u/255;
if strcmp(M.driver,'L298N')
    if abs(D) < 1, De = sign(D)*max(abs(D) - M.dD, 0); else, De = D; end
    V = De*M.Vs; Rt = M.R;
else
    V = D*M.Vs; Rt = M.R + D^2*M.Rs;
end
J = M.J + Jx; Tf = M.Tf + Tfx; rip = 0; if conRizado, rip = M.ripple; end
a = exp(-Rt*h/P.L);
for s = 1:nsub
    iss = (V - M.K*w)/Rt; i = iss + (i - iss)*a;
    Tfr = Tf*(1 + rip*sin(0.48*th));
    w = (w + h/J*(M.K*i - Tfr*tanh(w/2)))/(1 + h*M.B/J);
    th = th + h*w;
end
x = [i w th];
end
