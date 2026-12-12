function R = sim_lazo(P, M, C, E)
% SIM_LAZO  Simula el lazo REAL de un motor como lo ejecuta la ESP32:
%   planta no lineal continua (electrica + mecanica + friccion seca + punto duro del disco)
%   + driver (DRV8833 con caida de fuente / L298N con perdida de duty) + encoder cuantizado
%   (44 conteos/vuelta, velocidad por diferencia de 20 ms) + controlador discreto cada Ts
%   con saturacion +-255, anti-windup y feedforward.
%
%   M : P.M1, P.M2 o P.M3 (de plantas_motores)
%   C : controlador. Campos:
%       lazo = 'vel' (velocidad), 'pos' (posicion directa), 'cascada' (posicion -> velocidad)
%              'abierto' (u = E.ref(t), duty directo) o 'rele' (u = u0 +- d segun el signo
%              del error; C.var = 'vel' o 'pos'), para el metodo de Astrom-Hagglund
%       Kp, Ki, Kd   (lazo de velocidad, o de posicion si lazo = 'pos')
%       Kpp, Kip, Kdp (lazo externo de posicion en 'cascada')
%       Nf  filtro de la derivada (rad/s), ff (true/false) feedforward de la recta medida
%   E : escenario. Campos: T (s), ref = @(t) referencia (rad/s o rad), dref = @(t) derivada
%       (solo cascada, para feedforward), Jx, Tfx (carga extra en el eje), ripple (true/false),
%       w0 (velocidad inicial)
%   R : t, ref, y (velocidad o posicion medida), w (real), th (real), u (duty), i (corriente)

if ~isfield(C,'Kd'), C.Kd = 0; end
if ~isfield(C,'Kp'), C.Kp = 0; end
if ~isfield(C,'Ki'), C.Ki = 0; end
if ~isfield(C,'Nf'), C.Nf = 100; end
if ~isfield(C,'ff'), C.ff = true; end
if ~isfield(E,'Jx'), E.Jx = 0; end
if ~isfield(E,'Tfx'), E.Tfx = 0; end
if ~isfield(E,'ripple'), E.ripple = false; end
if ~isfield(E,'dref'), E.dref = @(t) 0; end
if ~isfield(E,'w0'), E.w0 = 0; end
if ~isfield(E,'th0'), E.th0 = 0; end

Ts = P.Ts; h = 2e-4; nsub = round(Ts/h); N = round(E.T/Ts);
J = M.J + E.Jx; Tf = M.Tf + E.Tfx; L = P.L; K = M.K; B = M.B;
rip = 0; if E.ripple && isfield(M,'ripple'), rip = M.ripple; end
rel = 0.48;   % frecuencia del punto duro: una vez por vuelta del disco

w = E.w0; th = E.th0; i = 0; u = 0; uprev = 0; integ = 0; integp = 0; dfilt = 0; eprev = 0; eprevp = 0; dfiltp = 0;
cnt = floor(th/(2*pi)*P.CPR); c0 = cnt; c1 = cnt;
R.t = (0:N-1)'*Ts; R.ref = zeros(N,1); R.y = zeros(N,1); R.w = zeros(N,1); R.th = zeros(N,1);
R.u = zeros(N,1); R.i = zeros(N,1); R.wref = zeros(N,1);

for k = 1:N
    t = (k-1)*Ts;
    % ---- medicion (encoder) ----
    c2 = floor(th/(2*pi)*P.CPR);
    w_est = (c2 - c0)/(2*Ts)*2*pi/P.CPR;  c0 = c1; c1 = c2;
    th_est = c2*2*pi/P.CPR;
    r = E.ref(t);
    % ---- controlador ----
    switch C.lazo
        case 'abierto'
            wr = NaN; y = w_est;
        case 'rele'
            if strcmp(C.var,'vel'), y = w_est; else, y = th_est; end
            wr = NaN;
        case 'vel'
            wr = r; y = w_est;
        case 'pos'
            y = th_est; wr = NaN;
        case 'cascada'
            y = th_est; ep = r - th_est;
            dp = (ep - eprevp)/Ts; dfiltp = dfiltp + Ts*C.Nf*(dp - dfiltp); eprevp = ep;
            if isfield(C,'rele_ext') && C.rele_ext
                wr = E.dref(t) + C.d*sign(ep + (ep == 0));      % rele en el lazo externo
            else
                iNp = integp + C.Kip*ep*Ts;
                wr = E.dref(t) + C.Kpp*ep + iNp + C.Kdp*dfiltp; integp = iNp;
            end
    end
    if strcmp(C.lazo,'abierto')
        e = 0; uff = r;
    elseif strcmp(C.lazo,'rele')
        e = 0; if r - y >= 0, uff = C.u0 + C.d; else, uff = C.u0 - C.d; end
    elseif strcmp(C.lazo,'pos')
        e = r - th_est; uff = 0;
        if isfield(C,'zm') && abs(e) <= C.zm*2*pi/P.CPR + 1e-9, e = 0; end   % zona muerta (cuentas)
    else
        e = wr - w_est;
        uff = 0;
        if C.ff && abs(wr) > 1, uff = sign(wr)*(abs(wr) + M.ff(2))/M.ff(1)*255; end
    end
    d = (e - eprev)/Ts; dfilt = dfilt + Ts*C.Nf*(d - dfilt); eprev = e;
    if k == 1, dfilt = 0; end
    iN = integ + C.Ki*e*Ts;
    u = uff + C.Kp*e + iN + C.Kd*dfilt;
    if abs(u) < P.umax, integ = iN; end          % anti-windup (integracion condicional)
    if strcmp(C.lazo,'vel') && r == 0, u = 0; integ = 0; end
    u = max(-P.umax, min(P.umax, u));
    if isfield(P,'du') && ~strcmp(C.lazo,'abierto'), u = uprev + max(-P.du, min(P.du, u - uprev)); end
    uprev = u;
    R.ref(k) = r; R.y(k) = y; R.u(k) = u; R.wref(k) = wr;
    % ---- driver ----
    D = u/255;
    if strcmp(M.driver,'L298N')
        if abs(D) < 1, De = sign(D)*max(abs(D) - M.dD, 0); else, De = D; end
        V = De*M.Vs; Rt = M.R;
    else
        V = D*M.Vs; Rt = M.R + D^2*M.Rs;
    end
    a = exp(-Rt*h/L);
    % ---- planta continua ----
    for s = 1:nsub
        iss = (V - K*w)/Rt; i = iss + (i - iss)*a;
        Tfr = Tf*(1 + rip*sin(rel*th));
        w = (w + h/J*(K*i - Tfr*tanh(w/2)))/(1 + h*B/J);
        th = th + h*w;
    end
    R.w(k) = w; R.th(k) = th; R.i(k) = i;
end
end
