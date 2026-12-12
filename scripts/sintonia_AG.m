function S = sintonia_AG(P, L, tipo, lb, ub, semilla)
% SINTONIA_AG  Algoritmo genetico (ga) que minimiza costo_lazo simulando el lazo real.
%   tipo: 'P','PI','PD','PID'. lb/ub: limites de [Kp Ki Kd].
if nargin < 6, semilla = 1; end
mascara = struct('P',[1 0 0],'PI',[1 1 0],'PD',[1 0 1],'PID',[1 1 1]); msk = logical(mascara.(tipo));
armar = @(x) local_armar(x, msk);
rng(semilla);
opts = optimoptions('ga', 'PopulationSize', 30, 'MaxGenerations', 20, 'MaxStallGenerations', 6, ...
    'FunctionTolerance', 1e-4, 'Display', 'off');
t0 = tic;
[x, F, ~, out] = ga(@(x) costo_lazo(P, L, armar(x)), sum(msk), [], [], [], [], lb(msk), ub(msk), [], opts);
S.metodo = 'Algoritmo genetico'; S.tipo = tipo; S.gan = armar(x); S.F = F; S.gen = out.generations;
S.evals = out.funccount; S.tiempo = toc(t0);
end
function g = local_armar(x, msk)
g = [0 0 0]; g(msk) = x;
end
