function [F, info, R] = costo_lazo(P, L, gan)
% Si L.escenarios = [fTf fVs; ...] existe, F es el promedio entre la planta nominal y las plantas
% perturbadas (friccion x fTf, fuente x fVs): asi el feedforward no es "perfecto" y se premia la
% accion integral, como pasa en los motores reales (modelo con 13-16 % de error).
[F, info, R] = costo_uno(P, L, gan);
if ~isfield(L,'escenarios') || F >= 1e6, return; end
Fs = F;
for k = 1:size(L.escenarios,1)
    Lk = L; Lk.M.Vs = L.M.Vs*L.escenarios(k,2); Tfx0 = 0; if isfield(L.E,'Tfx'), Tfx0 = L.E.Tfx; end
    Lk.E.Tfx = L.escenarios(k,1)*Tfx0 + (L.escenarios(k,1) - 1)*L.M.Tf;
    [Fk, ik] = costo_uno(P, Lk, gan); Fs(end+1) = Fk; info.rob(k) = ik; %#ok<AGROW>
end
F = mean(Fs); info.F_esc = Fs;
end

function [F, info, R] = costo_uno(P, L, gan)
% COSTO_LAZO  Funcion objetivo (la de la clase de algoritmos geneticos, adaptada al lazo real):
%   F = 100*ITAE + 1*max(0,OS-OS_max)^2 + 100*ess + 20*Ts/T + 5*sat  (suma de los tramos)
%   F = 1e6 si es inestable o no finito.  gan = [Kp Ki Kd] (en cascada: del lazo externo).
C = L.C; 
if strcmp(C.lazo,'cascada'), C.Kpp = gan(1); C.Kip = gan(2); C.Kdp = gan(3);
else, C.Kp = gan(1); C.Ki = gan(2); C.Kd = gan(3); end
F = 0; info = struct('OS',0,'Ts',0,'ess',0,'ITAE',0,'sat',0,'IAE',0,'t90',0,'osc',0);
try
    R = sim_lazo(P, L.M, C, L.E);
catch
    F = 1e6; R = []; return
end
y = R.y; t = R.t;
if isfield(L,'suav') && L.suav > 1, y = movmean(y, L.suav); end   % quita el ruido de cuantizacion del encoder
if any(~isfinite(y)), F = 1e6; return; end
if isfield(L,'seguimiento') && L.seguimiento
    if max(abs(R.ref - y)) > 20*L.seg(2,3) + 10, F = 1e6; return; end
elseif max(abs(y)) > 50*max(abs(L.seg(:,3))) + 100, F = 1e6; return
end
if isfield(L,'seguimiento') && L.seguimiento
    % Lazo de posicion que sigue una rampa (la fase del disco): se evalua el ERROR DE FASE.
    e = R.ref - y; sat = mean(abs(R.u) >= 254.5);
    k1 = t >= L.seg(1,1) & t < L.seg(1,2);            % seguimiento estable antes del salto
    k2 = t >= L.seg(2,1) & t < L.seg(2,2);            % respuesta al salto de fase
    e1 = sqrt(mean(e(k1).^2)); tk = t(k2) - L.seg(2,1); ek = e(k2); salto = L.seg(2,3);
    ib = find(abs(ek) > L.banda, 1, 'last'); if isempty(ib), Ts = 0; elseif ib >= numel(tk), Ts = NaN; else, Ts = tk(ib+1); end
    OS = max(0, -min(ek)/salto*100);                   % cruza al otro lado = sobrepaso
    itae = trapz(tk, tk.*abs(ek))/(salto*tk(end)^2/2); efin = sqrt(mean(ek(tk > 0.8*tk(end)).^2));
    if isnan(Ts), Ts = tk(end); efin = efin + salto; end
    F = 100*itae + max(0, OS - L.OS_max)^2 + 100*efin/salto + 100*e1/salto + 20*Ts/tk(end) + 5*sat;
    info = struct('OS',OS,'Ts',Ts,'ess',efin,'ITAE',itae,'sat',sat,'IAE',trapz(t, abs(e)),'t90',NaN,'osc',e1);
    if ~isfinite(F), F = 1e6; end
    return
end
for s = 1:size(L.seg,1)
    t0 = L.seg(s,1); t1 = L.seg(s,2); r = L.seg(s,3);
    m = metricas(t, y, r, t0, t1, L.banda);
    k = t >= t0 & t < t1; tk = t(k) - t0; dur = t1 - t0;
    i0 = find(t >= t0, 1); if i0 > 1, y0 = y(i0-1); else, y0 = y(i0); end
    esc = max(abs(r - y0), 1e-6);
    itae = trapz(tk, tk.*abs(r - y(k)))/(esc*dur^2/2);
    sat = mean(abs(R.u(k)) >= 254.5);
    ess = abs(m.ess)/esc; Ts = m.Ts; if isnan(Ts), Ts = dur; ess = ess + 1; end
    F = F + 100*itae + max(0, m.OS - L.OS_max)^2 + 100*ess + 20*Ts/dur + 5*sat;
    info.OS = max(info.OS, m.OS); info.Ts = max(info.Ts, Ts); info.ess = max(info.ess, abs(m.ess));
    info.ITAE = info.ITAE + itae; info.sat = max(info.sat, sat); info.IAE = info.IAE + m.IAE;
    info.t90 = max(info.t90, m.t90); info.osc = max(info.osc, m.osc);
end
if ~isfinite(F), F = 1e6; end
end
