function S = sintonia_LGR(G, OS, ya_pade)
% SINTONIA_LGR  Lugar de las raices como en clase:
%  1) K proporcional que pone los polos dominantes sobre la linea de zeta (OS dado).
%  2) Nuevo polo deseado con Ts y Tp a la mitad: s_d = 2*sigma + j*2*omega.
%  3) Cero(s) por la condicion de angulo y K por la condicion de magnitud en s_d.
%     PD: K(s+b)   PI: K(s+a)/s   PID: K(s+a)(s+b)/s con a entre 0 y el polo mas lento.
%  El retardo se aproxima con Pade de 1er orden.
if nargin < 3, ya_pade = false; end
if ya_pade, Gp = G; else, Gp = pade(G, 1); end
zeta = -log(OS/100)/sqrt(pi^2 + log(OS/100)^2);
Ks = logspace(-4, 4, 6000); zprev = NaN; Kz = NaN; pd = NaN;
for K = Ks
    p = pole(feedback(K*Gp, 1));
    if any(real(p) >= 0), break; end
    p = p(imag(p) >= 0); [~, i] = max(real(p)); pdom = p(i);    % polo dominante (el mas lento)
    if imag(pdom) < 1e-6, zprev = NaN; continue; end              % aun es real: seguir subiendo K
    z = -real(pdom)/abs(pdom);
    if z <= zeta, Kz = K; pd = pdom; break; end
    zprev = z;
end
if ~isnan(Kz) && isnan(zprev) && ~ya_pade && order(minreal(Gp)) > 3
    % El par dominante aparece ya por debajo de zeta (son los polos del lazo interno de la
    % cascada): la linea de zeta no se alcanza con la planta completa. Se usa el modelo
    % reducido de 2o orden (balred), que conserva el integrador y el polo lento.
    S = sintonia_LGR(balred(minreal(Gp), 2), OS, true);
    S.nota = 'modelo reducido de 2o orden (balred) de la planta del lazo externo';
    return
end
S.metodo = 'Lugar de las raices'; S.OS = OS; S.zeta = zeta; S.nota = 'planta completa con Pade(1)';
if isnan(Kz), error('Los polos dominantes no cruzan la linea de zeta.'); end
S.K_P = Kz; S.polo = pd; S.sd = 2*real(pd) + 1j*2*imag(pd); sd = S.sd;
pl = pole(Gp); a_pid = 0.5*min(abs(pl(real(pl) < 0)));
Gsd = evalfr(Gp, sd); phG = angle(Gsd);
need = wrapToPi(-pi - phG);                          % angulo que debe aportar el controlador
% PD: angle(sd+b) = need
S.g.P = [Kz 0 0];
S.g.PD = local_cero(need, sd, @(b) abs(sd + b)*abs(Gsd), @(K,b) [K*b 0 K]);
% PI: angle(sd+a) - angle(sd) = need
S.g.PI = local_cero(need + angle(sd), sd, @(a) abs(sd + a)/abs(sd)*abs(Gsd), @(K,a) [K a*K 0]);
S.PI_nota = 'cero por condicion de angulo en s_d';
if any(isnan(S.g.PI))
    % El PI solo atrasa fase: no puede llevar los polos a s_d (mas rapido). Se usa el PI ideal
    % de clase: cero cerca del origen (a = |sigma|/10) y K por magnitud en el polo dominante.
    a = abs(real(pd))/10; Gpd = evalfr(Gp, pd);
    K = 1/(abs(pd + a)/abs(pd)*abs(Gpd)); S.g.PI = [K a*K 0];
    S.PI_nota = 'PI ideal: cero en |sigma|/10, K por magnitud en el polo dominante (s_d no alcanzable)';
end
% PID: angle(sd+a) + angle(sd+b) - angle(sd) = need, a fijo
S.a_pid = a_pid;
S.g.PID = local_cero(need + angle(sd) - angle(sd + a_pid), sd, ...
    @(b) abs(sd + a_pid)*abs(sd + b)/abs(sd)*abs(Gsd), @(K,b) [K*(a_pid + b) K*a_pid*b K]);
end

function g = local_cero(th, sd, magf, gan)
th = wrapToPi(th);
if th <= 0 || th >= pi, g = [NaN NaN NaN]; return; end
c = -real(sd) + imag(sd)/tan(th);                    % posicion del cero (s + c)
if c <= 0, g = [NaN NaN NaN]; return; end
K = 1/magf(c); g = gan(K, c);
end
