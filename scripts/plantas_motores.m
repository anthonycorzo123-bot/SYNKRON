function P = plantas_motores()
P.Ts    = 0.01;
P.CPR   = 44;
P.L     = 1.5e-3;
P.theta = 0.02;
P.umax  = 255;
P.du    = 255*P.Ts/0.05;

P.M1.nombre = 'M1 llave';
P.M1.R = 12.785;  P.M1.K = 0.00975;  P.M1.J = 1.342e-6;  P.M1.B = 9.482e-7;  P.M1.Tf = 2.800e-4;
P.M1.driver = 'TB6612';
P.M1.Vs = 12;  P.M1.Rs = 0;  P.M1.dD = 0;
P.M1.ff = [1091 33];
P.M1.relacion = 1;
P.M1.D0 = 0.6;
P.M1.w_resonancia = [300 520];

P.M2.nombre = 'M2 avance';
P.M2.R = 5.363;  P.M2.K = 0.01232;  P.M2.J = 1.722e-6;  P.M2.B = 3.739e-7;  P.M2.Tf = 4.650e-3;
P.M2.driver = 'TB6612';
P.M2.Vs = 12;  P.M2.Rs = 0;  P.M2.dD = 0;
P.M2.reduccion = 56;
P.M2.ff = [961 162];
P.M2.r_mm = 21.7/P.M2.reduccion;
P.M2.carrera = [0 49.34];
P.M2.carrera_fisica = [0 60];
P.M2.D0 = 0.6;
P.M2.m_carro = 0;  P.M2.F_roce = 0;
P.M2.J_carro = 0;
P.M2.Tf_carro = 0;

P.M3.nombre = 'M3 disco';
P.M3.R = 5.063;  P.M3.K = 0.00748;  P.M3.J = 1.102e-5;  P.M3.B = 6.239e-5;  P.M3.Tf = 2.713e-3;
P.M3.driver = 'TB6612';
P.M3.Vs = 12;  P.M3.Rs = 0;  P.M3.dD = 0;
P.M3.ff = [242 37];
P.M3.relacion = -0.48;
P.M3.ripple = 0.30;
P.M3.D0 = 0.6;

for m = {'M1','M2','M3'}
    M = P.(m{1});
    Rt = M.R + M.D0^2*M.Rs;
    den = [P.L*M.J, Rt*M.J + P.L*M.B, Rt*M.B + M.K^2];
    M.Gw = tf(M.K*M.Vs/255, den);
    M.Gw.InputDelay = P.theta;
    M.Kg = dcgain(M.Gw);  p = pole(M.Gw); M.tau = -1/max(real(p));
    P.(m{1}) = M;
end
end
