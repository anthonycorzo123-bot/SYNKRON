function Res = sint_clasicos(nombre)
% SINT_CLASICOS  Ziegler-Nichols, Astrom-Hagglund (rele) y lugar de las raices para un lazo.
% Evalua P, PI, PD y PID de cada metodo en el lazo real simulado y guarda todo.
[P, Ls, raiz] = cargar_proyecto(); L = Ls.(nombre);
tipos = {'P','PI','PD','PID'}; Res = struct('metodo',{},'tipo',{},'gan',{},'F',{},'info',{});
fid = fopen(fullfile(raiz,'datos',['sintonia_' nombre '.txt']),'w');
fprintf(fid, '%s\n', L.titulo);
% --- 1) Ziegler-Nichols ---
try
    ZN = sintonia_ZN(L.G);
    fprintf(fid, 'Ziegler-Nichols: Kcr = %.4g, wcr = %.4g rad/s, Pcr = %.4g s\n', ZN.Kcr, ZN.wcr, ZN.Pcr);
    Res = local_eval(P, L, ZN, Res, tipos);
    f = figure('Visible','off'); margin(L.G); grid on; title(sprintf('%s - Ziegler-Nichols: Kcr = %.3g, Pcr = %.3g s', L.titulo, ZN.Kcr, ZN.Pcr));
    exportgraphics(f, fullfile(raiz,'imagenes',['04_ZN_' nombre '.png']), 'Resolution', 120); close(f);
catch err, fprintf(fid, 'Ziegler-Nichols: %s\n', err.message); end
% --- 2) Astrom-Hagglund (rele en el lazo real simulado) ---
try
    if strcmp(nombre,'M1_pos'), AH = sintonia_rele_cascada(P, L, L.d_rele, 3); else, AH = sintonia_rele(P, L, L.d_rele, 3); end
    fprintf(fid, 'Astrom-Hagglund: d = %.4g, a = %.4g, Pcr = %.4g s, Kcr = 4d/(pi a) = %.4g\n', AH.d, AH.a, AH.Pcr, AH.Kcr);
    Res = local_eval(P, L, AH, Res, tipos);
    f = figure('Visible','off','Position',[100 100 900 500]);
    if strcmp(nombre,'M1_pos'), yy = AH.R.ref - AH.R.y; lab = 'error de fase (rad)'; else, yy = AH.R.y; lab = L.unidad; end
    subplot(2,1,1); plot(AH.R.t, yy, 'b', 'LineWidth', 1.2); grid on; ylabel(lab);
    title(sprintf('%s - prueba con rele: a = %.3g, Pcr = %.3g s, Kcr = %.3g', L.titulo, AH.a, AH.Pcr, AH.Kcr));
    subplot(2,1,2); plot(AH.R.t, AH.R.u, 'r', 'LineWidth', 1); grid on; ylabel('Duty'); xlabel('t (s)');
    exportgraphics(f, fullfile(raiz,'imagenes',['04_rele_' nombre '.png']), 'Resolution', 120); close(f);
catch err, fprintf(fid, 'Astrom-Hagglund: %s\n', err.message); end
% --- 3) Lugar de las raices (OS 5 %) ---
try
    LG = sintonia_LGR(L.G, 5);
    fprintf(fid, 'Lugar de las raices: zeta = %.3f, K(P) = %.4g, polo dominante %s, s_d = %s, a(PID) = %.3g\n', ...
        LG.zeta, LG.K_P, num2str(LG.polo,4), num2str(LG.sd,4), LG.a_pid);
    fprintf(fid, '  modelo: %s. PI: %s\n', LG.nota, LG.PI_nota);
    Res = local_eval(P, L, LG, Res, tipos);
    f = figure('Visible','off'); rlocus(pade(L.G,1)); hold on; sgrid(LG.zeta, []); plot(real(LG.polo), imag(LG.polo), 'ks', real(LG.sd), imag(LG.sd), 'r*', 'MarkerSize', 10);
    pl = pole(pade(L.G,1)); lim = 3*max(abs(LG.sd)); axis([-lim lim/3 -lim lim]);
    title(sprintf('%s - lugar de las raices (zeta = %.2f)', L.titulo, LG.zeta));
    exportgraphics(f, fullfile(raiz,'imagenes',['04_LGR_' nombre '.png']), 'Resolution', 120); close(f);
catch err, fprintf(fid, 'Lugar de las raices: %s\n', err.message); end
for r = 1:numel(Res)
    fprintf(fid, '%-24s %-4s Kp=%9.4g Ki=%9.4g Kd=%9.4g  F=%9.4g  OS=%5.1f%%  Ts=%5.3f  ess=%7.3g  sat=%3.0f%%\n', Res(r).metodo, Res(r).tipo, Res(r).gan, Res(r).F, Res(r).info.OS, Res(r).info.Ts, Res(r).info.ess, 100*Res(r).info.sat);
end
fclose(fid);
save(fullfile(raiz,'datos',['resultados_' nombre '.mat']), 'Res');
type(fullfile(raiz,'datos',['sintonia_' nombre '.txt']));
end

function Res = local_eval(P, L, S, Res, tipos)
for k = 1:numel(tipos)
    g = S.g.(tipos{k});
    if any(isnan(g)), F = NaN; info = struct('OS',NaN,'Ts',NaN,'ess',NaN,'ITAE',NaN,'sat',NaN,'IAE',NaN,'t90',NaN,'osc',NaN);
    else, [F, info] = costo_lazo(P, L, g); end
    Res(end+1) = struct('metodo', S.metodo, 'tipo', tipos{k}, 'gan', g, 'F', F, 'info', info); %#ok<AGROW>
end
end
