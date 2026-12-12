function [P, Ls, raiz] = cargar_proyecto()
% CARGAR_PROYECTO  Parametros + lazos (con el lazo interno de M1 elegido, si ya existe).
raiz = fileparts(fileparts(mfilename('fullpath')));
P = plantas_motores(); S = load(fullfile(raiz,'datos','ripple_M3.mat')); P.M3.ripple = S.ripple_M3;
inner = [];
f = fullfile(raiz,'datos','eleccion.mat');
if exist(f,'file'), S = load(f); if isfield(S.eleccion,'M1_vel'), inner = S.eleccion.M1_vel.gan; end, end
Ls = definir_lazos(P, inner);
end
