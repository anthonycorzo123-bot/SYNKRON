function R = analizar_rotor(s, etiqueta)
% Analiza una corrida esp('s',...) de M3: perfil de |u3| por sector del disco y FFT.
if isnumeric(s), M = s; else, L = splitlines(s); i0 = find(startsWith(L,'k,'),1);
M = []; for i = i0+1:numel(L), v = sscanf(L{i}, '%f,')'; if numel(v) >= 9, M(end+1,1:9) = v(1:9); end, end, end
t = M(:,1)*0.01; c3 = M(:,4); u3 = M(:,7); w3r = M(:,9);
sel = t >= 1.5 & t <= 6.8;
thd = 0.48*c3*360/44;  thm = c3*360/44;
thd_u = interp1(t, thd, t-0.025, 'linear', 'extrap');
thm_u = interp1(t, thm, t-0.025, 'linear', 'extrap');
w = [nan(5,1); (c3(11:end)-c3(1:end-10))*2*pi/44/0.1; nan(5,1)];
a = abs(u3(sel)); ad = mod(abs(thd_u(sel)),360); am = mod(abs(thm_u(sel)),360);
sd = min(floor(ad/10)+1,36); sm = min(floor(am/10)+1,36);
pd = accumarray(sd, a, [36 1], @mean, NaN); pm = accumarray(sm, a, [36 1], @mean, NaN);
wd = accumarray(sd, abs(w(sel)), [36 1], @(x) mean(x,'omitnan'), NaN);
F = fft(fillmissing(pd,'linear'))/36*2; H = abs(F(2:7));
Fm = fft(fillmissing(pm,'linear'))/36*2; Hm = abs(Fm(2:4));
R.etq = etiqueta; R.w_ref = w3r(find(sel,1)); R.w_med = mean(w(sel),'omitnan');
R.duty = mean(a); R.duty_std = std(a); R.H = H'; R.Hm = Hm'; R.pd = pd; R.pm = pm; R.wd = wd;
R.dw = max(wd)-min(wd); R.vueltas = (max(ad)>350) * range(thd(sel))/360; R.t = t; R.u3 = u3; R.c3 = c3;
[~,R.ang_max] = max(pd); R.ang_max = (R.ang_max-0.5)*10;
fprintf('%s: w_ref %.0f  w_med %.1f  duty %.0f (std %.0f)  H1..6 [%s]  motor H1..3 [%s]  dw_sect %.1f  max en %.0f deg  vueltas disco %.1f\n', etiqueta, R.w_ref, R.w_med, R.duty, R.duty_std, sprintf('%.1f ',H), sprintf('%.1f ',Hm), R.dw, R.ang_max, R.vueltas);
end
