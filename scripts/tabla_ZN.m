function g = tabla_ZN(Kcr, Pcr)
% TABLA_ZN  Ganancias P, PI, PD y PID con la tabla de Ziegler-Nichols (la del profesor).
%   g.P = [Kp Ki Kd], g.PI, g.PD, g.PID   (Ki = Kp/Ti, Kd = Kp*Td)
Kc_P = 0.5*Kcr;  kP_P = Kc_P;
Kc_PI = 0.45*Kcr; Ti_PI = Pcr/1.2; kP_PI = Kc_PI; Ki_PI = kP_PI/Ti_PI;
Kc_PD = 0.6*Kcr; Td_PD = Pcr/8; kP_PD = Kc_PD; Kd_PD = kP_PD*Td_PD;
Kc_PID = 0.6*Kcr; Ti_PID = Pcr/2; Td_PID = Pcr/8; kP_PID = Kc_PID; Ki_PID = kP_PID/Ti_PID; Kd_PID = kP_PID*Td_PID;
g.P = [kP_P 0 0]; g.PI = [kP_PI Ki_PI 0]; g.PD = [kP_PD 0 Kd_PD]; g.PID = [kP_PID Ki_PID Kd_PID];
end
