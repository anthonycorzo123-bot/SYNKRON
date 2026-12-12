function actualizar_modelo(mdl)
% ACTUALIZAR_MODELO  Carga en el Model Workspace de un modelo de Simulink los parametros de las
% plantas (plantas_motores.m + datos\ripple_M3.mat) y las ganancias oficiales (datos\eleccion.mat).
% Es la UNICA forma de pasar numeros al modelo: no se escriben a mano en los bloques.
%   actualizar_modelo()                         -> Control_Sincronizacion
%   actualizar_modelo('Sincronizacion_Metodos') -> otro modelo que use los mismos nombres
% Variables que deja: M<n>_R, _K, _J, _B, _Tf, _Vs, _Rs, _dD, _rip (n = 1, 2, 3), L_arm, Ts, res_enc,
% Kp_/Ki_/Kd_ M3vel, M1vel, M1pos, M2pos, y relacion_disco. M2 incluye el carro (J y roce).
if nargin < 1, mdl = 'Control_Sincronizacion'; end
raiz = fileparts(fileparts(mfilename('fullpath')));
if ~bdIsLoaded(mdl), load_system(fullfile(raiz, 'modelos', [mdl '.slx'])); end
ws = get_param(mdl, 'ModelWorkspace');
P = plantas_motores();
S = load(fullfile(raiz, 'datos', 'ripple_M3.mat'), 'ripple_M3');
rip = [0 0 S.ripple_M3];
for n = 1:3
    M = P.(sprintf('M%d', n)); p = sprintf('M%d_', n);
    J = M.J; Tf = M.Tf;
    if n == 2, J = J + M.J_carro; Tf = Tf + M.Tf_carro; end
    ws.assignin([p 'R'], M.R);  ws.assignin([p 'K'], M.K);  ws.assignin([p 'J'], J);
    ws.assignin([p 'B'], M.B);  ws.assignin([p 'Tf'], Tf); ws.assignin([p 'Vs'], M.Vs);
    ws.assignin([p 'Rs'], M.Rs); ws.assignin([p 'dD'], M.dD); ws.assignin([p 'rip'], rip(n));
end
ws.assignin('L_arm', P.L); ws.assignin('Ts', P.Ts); ws.assignin('res_enc', 2*pi/P.CPR);
ws.assignin('relacion_disco', P.M3.relacion);
E = load(fullfile(raiz, 'datos', 'eleccion.mat'), 'eleccion'); E = E.eleccion;
mapa = {'M3_vel', 'M3vel'; 'M1_vel', 'M1vel'; 'M1_pos', 'M1pos'; 'M2_pos', 'M2pos'};
for k = 1:size(mapa, 1)
    g = E.(mapa{k,1}).gan;
    ws.assignin(['Kp_' mapa{k,2}], g(1)); ws.assignin(['Ki_' mapa{k,2}], g(2)); ws.assignin(['Kd_' mapa{k,2}], g(3));
end
save_system(mdl);
fprintf('%s actualizado: plantas de plantas_motores.m, ganancias de eleccion.mat\n', mdl);
end
