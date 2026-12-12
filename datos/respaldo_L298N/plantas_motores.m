function P = plantas_motores()
% PLANTAS_MOTORES  Parametros identificados de los 3 motores del proyecto de sincronizacion.
%   M1 = llave  (DRV8833, fuente 5 V, PWM en modo freno)
%   M2 = avance (L298N, fuente 12 V) - identificado SIN el carro (cremallera desacoplada)
%   M3 = disco  (L298N, fuente 12 V) - con el disco montado (tiene un punto duro por vuelta)
% Unidades: SI. Velocidades en rad/s del EJE DEL MOTOR. Entrada de control = duty (-255..255).
% Origen de los datos: escalones grabados con la ESP32 (encoder 44 conteos/vuelta + INA219),
% ajuste por minimos cuadrados/fminsearch en Documents\Control\identificacion.

% ---------------- Comunes del lazo real (firmware ESP32) ----------------
P.Ts    = 0.01;        % periodo del controlador (s)
P.CPR   = 44;          % conteos por vuelta del motor (11 PPR x 4)
P.L     = 1.5e-3;      % inductancia supuesta (H) - su efecto dura < 1 ms
P.theta = 0.015;       % retardo equivalente del lazo (s): ZOH Ts/2 + ventana de velocidad de 20 ms
P.umax  = 255;         % duty maximo

% ---------------- M1: llave ----------------
P.M1.nombre = 'M1 llave';
P.M1.R = 12.785;  P.M1.K = 0.0100;  P.M1.J = 1.806e-6;  P.M1.B = 9.482e-7;  P.M1.Tf = 6.216e-4;
P.M1.driver = 'DRV8833';
P.M1.Vs = 4.96;   % fuente vista por el motor (V)
P.M1.Rs = 6.16;   % resistencia de fuente + cables (ohm): V = D*(Vs - Rs*D*i)
P.M1.dD = 0;      % duty perdido por conmutacion (DRV8833 = 0)
P.M1.ff = [366 52];  % recta medida: w = 366*D - 52  (D = duty/255)
P.M1.relacion = 1;   % angulo de la llave = angulo del motor
P.M1.D0 = 0.6;       % punto de linealizacion

% ---------------- M2: avance (cremallera) ----------------
P.M2.nombre = 'M2 avance';
P.M2.R = 5.363;  P.M2.K = 0.01144;  P.M2.J = 1.115e-5;  P.M2.B = 3.739e-7;  P.M2.Tf = 6.256e-3;
P.M2.driver = 'L298N';
P.M2.Vs = 9.95;  P.M2.Rs = 0;  P.M2.dD = 0.117;
P.M2.ff = [729 268];
P.M2.r_mm = 24;      % mm de cremallera por rad del motor (radio primitivo 24 mm, 1:1)
P.M2.carrera = [0 26];  % con el cero ('h') a 8 mm de luz: llave dentro desde 8 mm, choque a ~28 mm.
P.M2.carrera_old = [0 20];  % recorrido seguro (mm). Fusion: la punta de la llave esta a 2,4 mm del disco
                        % (18 mm, ranura pasante) y choca con la base a ~23 mm
P.M2.D0 = 0.6;
% Estimacion del carro (NO medido): masa ~0.4 kg y roce ~0.3 N (ajustar al medir).
% Ojo: con el motor directo (sin reductora) y 24 mm de radio, el par de arranque a 12 V es
% K*Vs/R = 0.021 N.m -> 0.88 N en la cremallera, menos 0.26 N de friccion propia del motor:
% si el carro necesita mas de ~0.6 N para moverse, M2 no lo puede empujar.
P.M2.m_carro = 0.4;  P.M2.F_roce = 0.3;
P.M2.J_carro = P.M2.m_carro*(P.M2.r_mm/1000)^2;   % kg.m2 reflejado al motor
P.M2.Tf_carro = P.M2.F_roce*(P.M2.r_mm/1000);     % N.m

% ---------------- M3: disco ----------------
P.M3.nombre = 'M3 disco';
P.M3.R = 5.063;  P.M3.K = 0.009107;  P.M3.J = 8.884e-6;  P.M3.B = 6.239e-5;  P.M3.Tf = 4.048e-3;
P.M3.driver = 'L298N';
P.M3.Vs = 9.5;   P.M3.Rs = 0;  P.M3.dD = 0.12;
P.M3.ff = [167 52];
P.M3.relacion = -0.48;   % angulo del disco = -0.48 * angulo del motor
P.M3.ripple = 0.30;      % variacion de la friccion por vuelta del disco (se ajusta en modelos_lineales.m)
P.M3.D0 = 0.6;

% ---------------- Modelos lineales w/u (u = duty en conteos) ----------------
for m = {'M1','M2','M3'}
    M = P.(m{1});
    Rt = M.R + M.D0^2*M.Rs;                    % resistencia total linealizada
    den = [P.L*M.J, Rt*M.J + P.L*M.B, Rt*M.B + M.K^2];
    M.Gw = tf(M.K*M.Vs/255, den);              % (rad/s) por conteo de duty
    M.Gw.InputDelay = P.theta;
    M.Kg = dcgain(M.Gw);  p = pole(M.Gw); M.tau = -1/max(real(p));
    P.(m{1}) = M;
end
end
