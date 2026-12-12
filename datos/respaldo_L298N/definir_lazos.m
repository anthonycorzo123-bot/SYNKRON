function Ls = definir_lazos(P, inner_M1)
% DEFINIR_LAZOS  Los 4 lazos a sintonizar, con su planta lineal (para ZN y LGR), el escenario de
% prueba en el lazo real (para comparar y para el AG) y la prueba con rele (Astrom-Hagglund).
%   inner_M1 = [Kp Ki Kd] del lazo de velocidad de M1 ya elegido (para la cascada de posicion).
s = tf('s');
% ---------- M3: velocidad del disco (maestro) ----------
L.nombre = 'M3_vel'; L.titulo = 'M3 disco - velocidad'; L.M = P.M3; L.G = P.M3.Gw; L.var = 'vel';
L.C = struct('lazo','vel','ff',true,'Nf',100);
L.E = struct('T',3.3,'ripple',true,'ref',@(t) (t>=0.3 & t<1.8)*100 + (t>=1.8)*60);
L.seg = [0.3 1.8 100; 1.8 3.3 60]; L.banda = 14.3; L.OS_max = 25; L.unidad = 'rad/s'; L.suav = 5;   % OS_max 25: el rizado del disco ya da ~15-20 %
L.u0 = (70 + P.M3.ff(2))/P.M3.ff(1)*255; L.d_rele = 40;
L.E_rele = struct('ripple',true,'ref',@(t) 70);
L.lb = [0 0 0]; L.ub = [10 100 0.3];
L.escenarios = [1.25 0.95];   % friccion +25 %, fuente -5 % (robustez)
Ls.M3_vel = L;
% ---------- M1: velocidad de la llave (lazo interno) ----------
L.nombre = 'M1_vel'; L.titulo = 'M1 llave - velocidad'; L.M = P.M1; L.G = P.M1.Gw; L.var = 'vel';
L.C = struct('lazo','vel','ff',true,'Nf',100);
L.E = struct('T',3.3,'ripple',false,'ref',@(t) (t>=0.3 & t<1.8)*150 + (t>=1.8)*80);
L.seg = [0.3 1.8 150; 1.8 3.3 80]; L.banda = 7.2; L.OS_max = 10; L.unidad = 'rad/s'; L.suav = 3;
L.u0 = (150 + P.M1.ff(2))/P.M1.ff(1)*255; L.d_rele = 50;
L.E_rele = struct('ripple',false,'ref',@(t) 150);
L.lb = [0 0 0]; L.ub = [10 100 0.3];
L.escenarios = [1.25 0.95];   % friccion +25 %, fuente -5 % (robustez)
Ls.M1_vel = L;
% ---------- M2: posicion del carro ----------
L.nombre = 'M2_pos'; L.titulo = 'M2 avance - posicion (con carro)'; L.M = P.M2; L.var = 'pos';
M = P.M2; Jt = M.J + M.J_carro; Rt = M.R + M.D0^2*M.Rs;          % planta con la inercia del carro
Gw2 = tf(M.K*M.Vs/255, [P.L*Jt, Rt*Jt + P.L*M.B, Rt*M.B + M.K^2]); Gw2.InputDelay = P.theta;
L.G = Gw2/s;
L.C = struct('lazo','pos','ff',false,'Nf',100,'zm',1);   % zona muerta de +-1 cuenta: evita el cascabeleo
x1 = 15/P.M2.r_mm; x2 = 3/P.M2.r_mm;            % 15 mm y 3 mm en rad del motor (carrera real 0-20 mm)
L.E = struct('T',3.3,'ripple',false,'Jx',M.J_carro,'Tfx',M.Tf_carro,'ref',@(t) (t>=0.3 & t<1.8)*x1 + (t>=1.8)*x2);
L.seg = [0.3 1.8 x1; 1.8 3.3 x2]; L.banda = 1.5*2*pi/44; L.OS_max = 5; L.unidad = 'rad'; L.suav = 1;
L.u0 = 0; L.d_rele = 150;
L.E_rele = struct('ripple',false,'Jx',M.J_carro,'Tfx',M.Tf_carro,'ref',@(t) x1);
L.lb = [0 0 0]; L.ub = [2000 2000 60];
L.escenarios = [1.25 0.95];   % friccion +25 %, fuente -5 % (robustez)
Ls.M2_pos = L;
% ---------- M1: posicion (fase) de la llave en cascada ----------
if nargin > 1 && ~isempty(inner_M1)
    L = struct(); L.nombre = 'M1_pos'; L.titulo = 'M1 llave - fase (cascada)'; L.M = P.M1; L.var = 'pos';
    Cin = pid(inner_M1(1), inner_M1(2), inner_M1(3), 1/100);
    Tin = feedback(Cin*pade(P.M1.Gw,1), 1);           % lazo de velocidad cerrado
    L.G = Tin/s; L.G.InputDelay = P.Ts;                 % + un periodo de muestreo del lazo externo
    L.C = struct('lazo','cascada','ff',true,'Nf',100,'Kp',inner_M1(1),'Ki',inner_M1(2),'Kd',inner_M1(3));
    wd = 48; salto = 60*pi/180;                         % disco a 100 rad/s de motor -> llave a 48 rad/s
    L.E = struct('T',3.5,'ripple',false,'ref',@(t) (t>=0.3).*(wd*(t-0.3)) + (t>=2.0)*salto, 'dref',@(t) (t>=0.3)*wd);
    L.seguimiento = true; L.seg = [1.0 2.0 0; 2.0 3.5 salto]; L.banda = 1.5*2*pi/44; L.OS_max = 10; L.unidad = 'rad'; L.suav = 1;   % banda +-1 cuenta (12 grados)
    L.d_rele = 30; L.u0 = 0;
    L.E_rele = struct('ripple',false,'ref',@(t) (t>=0.3).*(wd*(t-0.3)),'dref',@(t) (t>=0.3)*wd);
    L.lb = [0 0 0]; L.ub = [80 400 3];
    L.escenarios = [1.25 0.95];   % friccion +25 %, fuente -5 % (robustez)
    Ls.M1_pos = L;
end
end
