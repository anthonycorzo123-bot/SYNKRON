function armar_modelo_control(parte)
% ARMAR_MODELO_CONTROL  Arma en Simulink (modelos\Control_Sincronizacion.slx) los lazos del proyecto,
% igual que en la ESP32: control discreto a 10 ms, encoder de 44 cuentas (cuantizador + retenedor),
% velocidad por diferencia de 2 periodos, feedforward, saturacion +-255 con anti-windup (clamping)
% y la planta no lineal de cada motor (copiada de Plantas_Motores.slx, sin modificar ese archivo).
%   parte: 'nuevo'  -> crea el modelo y su Model Workspace
%          'M3_vel' | 'M1_vel' | 'M1_pos' | 'M2_pos' -> agrega el lazo y su prueba con rele
% Cada lazo usa las variables Kp_<lazo>, Ki_<lazo>, Kd_<lazo> del Model Workspace.
raiz = fileparts(fileparts(mfilename('fullpath')));
mdl = 'Control_Sincronizacion'; arch = fullfile(raiz, 'modelos', [mdl '.slx']);
load_system(fullfile(raiz, 'modelos', 'Plantas_Motores.slx'));
switch parte
    case 'nuevo'
        if exist(arch, 'file'), error('Ya existe %s: no se sobrescribe.', arch); end
        new_system(mdl);
        set_param(mdl, 'Solver', 'ode23t', 'MaxStep', '1e-3', 'StopTime', '3.5', 'ZeroCrossControl', 'DisableAll');
        wsP = get_param('Plantas_Motores', 'ModelWorkspace'); ws = get_param(mdl, 'ModelWorkspace');
        v = wsP.whos;
        for k = 1:numel(v), ws.assignin(v(k).name, wsP.getVariable(v(k).name)); end
        P = plantas_motores(); S = load(fullfile(raiz, 'datos', 'ripple_M3.mat'));
        ws.assignin('M3_rip', S.ripple_M3);
        ws.assignin('M2_J', P.M2.J + P.M2.J_carro);          % carro de la cremallera
        ws.assignin('M2_Tf', P.M2.Tf + P.M2.Tf_carro);
        ws.assignin('Ts', 0.01); ws.assignin('res_enc', 2*pi/44);
        % ganancias implementadas (se cambian desde el script de simulacion)
        g = struct('M3vel', [9.321 0 0], 'M1vel', [6 28.3 0], 'M1pos', [8 0 0], 'M2pos', [838.4 0 25.87]);
        for c = fieldnames(g)'
            ws.assignin(['Kp_' c{1}], g.(c{1})(1)); ws.assignin(['Ki_' c{1}], g.(c{1})(2)); ws.assignin(['Kd_' c{1}], g.(c{1})(3));
        end
        ws.assignin('d_M3vel', 40); ws.assignin('u0_M3vel', (70 + 52)/167*255); ws.assignin('r0_M3vel', 70);
        ws.assignin('d_M1vel', 50); ws.assignin('u0_M1vel', (150 + 52)/366*255); ws.assignin('r0_M1vel', 150);
        ws.assignin('d_M2pos', 150); ws.assignin('r0_M2pos', 15/24);
        ws.assignin('d_M1pos', 30);
        an = Simulink.Annotation(mdl, sprintf(['Control de sincronizacion llave-disco-cremallera (Control Industrial I)\n' ...
            'Control discreto Ts = 10 ms, encoder 44 cuentas/vuelta, saturacion +-255, planta no lineal de cada motor'])); an.Position = [30 15 1100 55]; an.FontSize = 14;
        save_system(mdl, arch);
    case 'M3_vel'
        abrir(mdl, arch); fila_vel(mdl, 'M3vel', 'M3', 1, 100, 60, [167 52], 'M3 DISCO - lazo de velocidad (P/PI/PD/PID)');
        fila_rele_vel(mdl, 'M3vel', 'M3', 2, 'M3 DISCO - prueba con rele (Astrom-Hagglund): u = u0 +- d');
        save_system(mdl);
    case 'M1_vel'
        abrir(mdl, arch); fila_vel(mdl, 'M1vel', 'M1', 3, 150, 80, [366 52], 'M1 LLAVE - lazo interno de velocidad (P/PI/PD/PID)');
        fila_rele_vel(mdl, 'M1vel', 'M1', 4, 'M1 LLAVE - prueba con rele del lazo interno: u = u0 +- d');
        save_system(mdl);
    case 'M1_pos'
        abrir(mdl, arch); fila_cascada(mdl, 5, false, ['M1 LLAVE - CASCADA: lazo externo de fase (Kp/Ki/Kd_M1pos) + feedforward de la ' ...
            'velocidad del disco + lazo interno de velocidad (Kp/Ki_M1vel)']);
        fila_cascada(mdl, 6, true, 'M1 LLAVE - prueba con rele del lazo externo (con el lazo interno cerrado)');
        save_system(mdl);
    case 'M2_pos'
        abrir(mdl, arch); fila_pos(mdl, 7, 'M2 CREMALLERA - lazo de posicion (con el carro), zona muerta +-1 cuenta');
        fila_rele_pos(mdl, 8, 'M2 CREMALLERA - prueba con rele de posicion');
        save_system(mdl);
end
end

% ------------------------------------------------------------------------------------------------
function abrir(mdl, arch)
if ~bdIsLoaded(mdl), load_system(arch); end
end

function y = Y(fila), y = 140 + (fila - 1)*230; end

function h = B(mdl, nombre, lib, pos, varargin)
h = add_block(lib, [mdl '/' nombre], 'Position', pos, 'ShowName', 'off', varargin{:});
end

function L(mdl, a, b, nombre)
h = add_line(mdl, a, b, 'autorouting', 'smart');
if nargin > 3, set_param(h, 'Name', nombre); end
end

function titulo(mdl, fila, txt)
a = Simulink.Annotation(mdl, txt); a.Position = [30 Y(fila)-50 1100 Y(fila)-25]; a.FontSize = 12; a.FontWeight = 'bold';
end

function planta(mdl, p, motor, x, y)
add_block(['Plantas_Motores/' motor], [mdl '/' p 'planta'], 'Position', [x y-5 x+110 y+75]);
B(mdl, [p 'term1'], 'simulink/Sinks/Terminator', [x+150 y-5 x+165 y+10]);
B(mdl, [p 'term3'], 'simulink/Sinks/Terminator', [x+150 y+60 x+165 y+75]);
L(mdl, [p 'planta/1'], [p 'term1/1']); L(mdl, [p 'planta/3'], [p 'term3/1']);
end

function encoder(mdl, p, x, y, conVel)
% angulo -> cuantizador (1 cuenta) -> retenedor 10 ms [-> velocidad (c[k]-c[k-2])/(2Ts)]
B(mdl, [p 'quant'], 'simulink/Discontinuities/Quantizer', [x y x+40 y+30], 'QuantizationInterval', 'res_enc');
B(mdl, [p 'zohy'], 'simulink/Discrete/Zero-Order Hold', [x+70 y x+100 y+30], 'SampleTime', 'Ts');
L(mdl, [p 'quant/1'], [p 'zohy/1']);
if conVel
    B(mdl, [p 'der'], 'simulink/Discrete/Discrete Transfer Fcn', [x+130 y-5 x+220 y+35], ...
        'Numerator', '[1 0 -1]', 'Denominator', '[2*Ts 0 0]', 'SampleTime', 'Ts');
    L(mdl, [p 'zohy/1'], [p 'der/1']);
end
end

function pid(mdl, nombre, lazo, pos, limitar)
h = add_block('simulink/Discrete/Discrete PID Controller', [mdl '/' nombre], 'Position', pos, 'ShowName', 'off', ...
    'P', ['Kp_' lazo], 'I', ['Ki_' lazo], 'D', ['Kd_' lazo], 'N', '100', 'SampleTime', 'Ts', ...
    'IntegratorMethod', 'Forward Euler', 'FilterMethod', 'Forward Euler');
if limitar
    set_param(h, 'LimitOutput', 'on', 'UpperSaturationLimit', '255', 'LowerSaturationLimit', '-255', 'AntiWindupMode', 'clamping');
end
end

function salidas(mdl, p, y, nombres, fuentes)
% Scope con las senales nombradas + To Workspace de cada una
n = numel(fuentes);
B(mdl, [p 'scope'], 'simulink/Sinks/Scope', [1400 y 1430 y+20+15*n], 'NumInputPorts', num2str(n));
for k = 1:n
    L(mdl, fuentes{k}, sprintf('%sscope/%d', p, k), nombres{k});
    B(mdl, sprintf('%sws%d', p, k), 'simulink/Sinks/To Workspace', [1470 y-20+35*k 1540 y+35*k], ...
        'VariableName', sprintf('%s%s', p, regexprep(nombres{k}, '\W', '')), 'SaveFormat', 'Timeseries');
    L(mdl, fuentes{k}, sprintf('%sws%d/1', p, k));
end
end

% ---------------------------------- lazo de velocidad ----------------------------------------
function fila_vel(mdl, lz, motor, fila, r1, r2, ff, txt)
p = [lz '_']; y = Y(fila); titulo(mdl, fila, txt);
B(mdl, [p 'ref1'], 'simulink/Sources/Step', [30 y 60 y+30], 'Time', '0.3', 'After', num2str(r1));
B(mdl, [p 'ref2'], 'simulink/Sources/Step', [30 y+50 60 y+80], 'Time', '1.8', 'After', num2str(r2 - r1));
B(mdl, [p 'sumr'], 'simulink/Math Operations/Sum', [100 y+25 120 y+45], 'Inputs', '++');
B(mdl, [p 'zohr'], 'simulink/Discrete/Zero-Order Hold', [150 y+20 180 y+50], 'SampleTime', 'Ts');
B(mdl, [p 'sume'], 'simulink/Math Operations/Sum', [240 y+25 260 y+45], 'Inputs', '+-');
pid(mdl, [p 'pid'], lz, [300 y+15 380 y+55], true);
B(mdl, [p 'ff'], 'simulink/User-Defined Functions/Fcn', [240 y+90 380 y+120], ...
    'Expr', sprintf('sgn(u(1))*(abs(u(1))+%g)/%g*255*(abs(u(1))>1)', ff(2), ff(1)));
B(mdl, [p 'sumu'], 'simulink/Math Operations/Sum', [430 y+25 450 y+45], 'Inputs', '++');
B(mdl, [p 'sat'], 'simulink/Discontinuities/Saturation', [490 y+20 530 y+50], 'UpperLimit', '255', 'LowerLimit', '-255', 'ZeroCross', 'off');
planta(mdl, p, motor, 590, y);
encoder(mdl, p, 800, y + 120, true);
L(mdl, [p 'ref1/1'], [p 'sumr/1']); L(mdl, [p 'ref2/1'], [p 'sumr/2']); L(mdl, [p 'sumr/1'], [p 'zohr/1']);
L(mdl, [p 'zohr/1'], [p 'sume/1']); L(mdl, [p 'zohr/1'], [p 'ff/1']);
L(mdl, [p 'sume/1'], [p 'pid/1']); L(mdl, [p 'pid/1'], [p 'sumu/1']); L(mdl, [p 'ff/1'], [p 'sumu/2']);
L(mdl, [p 'sumu/1'], [p 'sat/1']); L(mdl, [p 'sat/1'], [p 'planta/1']);
L(mdl, [p 'planta/2'], [p 'quant/1']); L(mdl, [p 'der/1'], [p 'sume/2']);
salidas(mdl, p, y, {'r(t)', 'y', 'u'}, {[p 'zohr/1'], [p 'der/1'], [p 'sat/1']});
end

function fila_rele_vel(mdl, lz, motor, fila, txt)
p = [lz '_R_']; y = Y(fila); titulo(mdl, fila, txt);
B(mdl, [p 'ref'], 'simulink/Sources/Constant', [30 y+20 70 y+50], 'Value', ['r0_' lz]);
B(mdl, [p 'zohr'], 'simulink/Discrete/Zero-Order Hold', [150 y+20 180 y+50], 'SampleTime', 'Ts');
B(mdl, [p 'sume'], 'simulink/Math Operations/Sum', [240 y+25 260 y+45], 'Inputs', '+-');
B(mdl, [p 'rele'], 'simulink/Discontinuities/Relay', [300 y+20 340 y+50], 'OnSwitchValue', 'eps', 'OffSwitchValue', '-eps', ...
    'OnOutputValue', ['d_' lz], 'OffOutputValue', ['-d_' lz], 'ZeroCross', 'off');
B(mdl, [p 'u0'], 'simulink/Sources/Constant', [300 y+90 360 y+120], 'Value', ['u0_' lz]);
B(mdl, [p 'sumu'], 'simulink/Math Operations/Sum', [430 y+25 450 y+45], 'Inputs', '++');
B(mdl, [p 'sat'], 'simulink/Discontinuities/Saturation', [490 y+20 530 y+50], 'UpperLimit', '255', 'LowerLimit', '-255', 'ZeroCross', 'off');
planta(mdl, p, motor, 590, y);
encoder(mdl, p, 800, y + 120, true);
L(mdl, [p 'ref/1'], [p 'zohr/1']); L(mdl, [p 'zohr/1'], [p 'sume/1']); L(mdl, [p 'sume/1'], [p 'rele/1']);
L(mdl, [p 'rele/1'], [p 'sumu/1']); L(mdl, [p 'u0/1'], [p 'sumu/2']); L(mdl, [p 'sumu/1'], [p 'sat/1']);
L(mdl, [p 'sat/1'], [p 'planta/1']); L(mdl, [p 'planta/2'], [p 'quant/1']); L(mdl, [p 'der/1'], [p 'sume/2']);
salidas(mdl, p, y, {'r(t)', 'y', 'u'}, {[p 'zohr/1'], [p 'der/1'], [p 'sat/1']});
end

% ---------------------------------- cascada de la llave ---------------------------------------
function fila_cascada(mdl, fila, conRele, txt)
if conRele, p = 'M1pos_R_'; else, p = 'M1pos_'; end
y = Y(fila); titulo(mdl, fila, txt);
B(mdl, [p 'rampa'], 'simulink/Sources/Ramp', [30 y 60 y+30], 'Slope', '48', 'Start', '0.3');
if ~conRele
    B(mdl, [p 'salto'], 'simulink/Sources/Step', [30 y+45 60 y+75], 'Time', '2.0', 'After', '60*pi/180');
else
    B(mdl, [p 'salto'], 'simulink/Sources/Constant', [30 y+45 60 y+75], 'Value', '0');
end
B(mdl, [p 'sumr'], 'simulink/Math Operations/Sum', [90 y+25 110 y+45], 'Inputs', '++');
B(mdl, [p 'zohr'], 'simulink/Discrete/Zero-Order Hold', [130 y+20 160 y+50], 'SampleTime', 'Ts');
B(mdl, [p 'dref'], 'simulink/Sources/Step', [130 y+100 160 y+130], 'Time', '0.3', 'After', '48');
B(mdl, [p 'zohd'], 'simulink/Discrete/Zero-Order Hold', [190 y+100 220 y+130], 'SampleTime', 'Ts');
B(mdl, [p 'sumeo'], 'simulink/Math Operations/Sum', [200 y+25 220 y+45], 'Inputs', '+-');
if conRele
    B(mdl, [p 'ext'], 'simulink/Discontinuities/Relay', [250 y+20 300 y+50], 'OnSwitchValue', 'eps', 'OffSwitchValue', '-eps', ...
        'OnOutputValue', 'd_M1pos', 'OffOutputValue', '-d_M1pos', 'ZeroCross', 'off');
else
    pid(mdl, [p 'ext'], 'M1pos', [250 y+15 320 y+55], false);
end
B(mdl, [p 'sumw'], 'simulink/Math Operations/Sum', [350 y+25 370 y+45], 'Inputs', '++');
B(mdl, [p 'sumei'], 'simulink/Math Operations/Sum', [410 y+25 430 y+45], 'Inputs', '+-');
pid(mdl, [p 'int'], 'M1vel', [460 y+15 530 y+55], true);
B(mdl, [p 'ff'], 'simulink/User-Defined Functions/Fcn', [410 y+90 540 y+120], 'Expr', 'sgn(u(1))*(abs(u(1))+52)/366*255*(abs(u(1))>1)');
B(mdl, [p 'sumu'], 'simulink/Math Operations/Sum', [570 y+25 590 y+45], 'Inputs', '++');
B(mdl, [p 'sat'], 'simulink/Discontinuities/Saturation', [620 y+20 660 y+50], 'UpperLimit', '255', 'LowerLimit', '-255', 'ZeroCross', 'off');
planta(mdl, p, 'M1', 700, y);
encoder(mdl, p, 900, y + 130, true);
L(mdl, [p 'rampa/1'], [p 'sumr/1']); L(mdl, [p 'salto/1'], [p 'sumr/2']); L(mdl, [p 'sumr/1'], [p 'zohr/1']);
L(mdl, [p 'zohr/1'], [p 'sumeo/1']); L(mdl, [p 'sumeo/1'], [p 'ext/1']); L(mdl, [p 'ext/1'], [p 'sumw/1']);
L(mdl, [p 'dref/1'], [p 'zohd/1']); L(mdl, [p 'zohd/1'], [p 'sumw/2']);
L(mdl, [p 'sumw/1'], [p 'sumei/1']); L(mdl, [p 'sumw/1'], [p 'ff/1']);
L(mdl, [p 'sumei/1'], [p 'int/1']); L(mdl, [p 'int/1'], [p 'sumu/1']); L(mdl, [p 'ff/1'], [p 'sumu/2']);
L(mdl, [p 'sumu/1'], [p 'sat/1']); L(mdl, [p 'sat/1'], [p 'planta/1']); L(mdl, [p 'planta/2'], [p 'quant/1']);
L(mdl, [p 'zohy/1'], [p 'sumeo/2']); L(mdl, [p 'der/1'], [p 'sumei/2']);
salidas(mdl, p, y, {'theta_ref', 'theta', 'e_fase', 'u'}, {[p 'zohr/1'], [p 'zohy/1'], [p 'sumeo/1'], [p 'sat/1']});
end

% ---------------------------------- posicion de la cremallera ---------------------------------
function fila_pos(mdl, fila, txt)
p = 'M2pos_'; y = Y(fila); titulo(mdl, fila, txt);
B(mdl, [p 'ref1'], 'simulink/Sources/Step', [30 y 60 y+30], 'Time', '0.3', 'After', '15/24');
B(mdl, [p 'ref2'], 'simulink/Sources/Step', [30 y+50 60 y+80], 'Time', '1.8', 'After', '(3-15)/24');
B(mdl, [p 'sumr'], 'simulink/Math Operations/Sum', [100 y+25 120 y+45], 'Inputs', '++');
B(mdl, [p 'zohr'], 'simulink/Discrete/Zero-Order Hold', [150 y+20 180 y+50], 'SampleTime', 'Ts');
B(mdl, [p 'sume'], 'simulink/Math Operations/Sum', [240 y+25 260 y+45], 'Inputs', '+-');
B(mdl, [p 'zm'], 'simulink/User-Defined Functions/Fcn', [280 y+20 380 y+50], 'Expr', 'u(1)*(abs(u(1))>2*pi/44+1e-6)');
pid(mdl, [p 'pid'], 'M2pos', [400 y+15 470 y+55], true);
B(mdl, [p 'sat'], 'simulink/Discontinuities/Saturation', [500 y+20 540 y+50], 'UpperLimit', '255', 'LowerLimit', '-255', 'ZeroCross', 'off');
planta(mdl, p, 'M2', 590, y);
encoder(mdl, p, 800, y + 120, false);
B(mdl, [p 'mm'], 'simulink/Math Operations/Gain', [1200 y+60 1240 y+90], 'Gain', '24');
B(mdl, [p 'mmr'], 'simulink/Math Operations/Gain', [1200 y+5 1240 y+35], 'Gain', '24');
L(mdl, [p 'ref1/1'], [p 'sumr/1']); L(mdl, [p 'ref2/1'], [p 'sumr/2']); L(mdl, [p 'sumr/1'], [p 'zohr/1']);
L(mdl, [p 'zohr/1'], [p 'sume/1']); L(mdl, [p 'sume/1'], [p 'zm/1']); L(mdl, [p 'zm/1'], [p 'pid/1']);
L(mdl, [p 'pid/1'], [p 'sat/1']); L(mdl, [p 'sat/1'], [p 'planta/1']); L(mdl, [p 'planta/2'], [p 'quant/1']);
L(mdl, [p 'zohy/1'], [p 'sume/2']); L(mdl, [p 'zohy/1'], [p 'mm/1']); L(mdl, [p 'zohr/1'], [p 'mmr/1']);
salidas(mdl, p, y, {'r_mm', 'x_mm', 'u'}, {[p 'mmr/1'], [p 'mm/1'], [p 'sat/1']});
end

function fila_rele_pos(mdl, fila, txt)
p = 'M2pos_R_'; y = Y(fila); titulo(mdl, fila, txt);
B(mdl, [p 'ref'], 'simulink/Sources/Constant', [30 y+20 70 y+50], 'Value', 'r0_M2pos');
B(mdl, [p 'zohr'], 'simulink/Discrete/Zero-Order Hold', [150 y+20 180 y+50], 'SampleTime', 'Ts');
B(mdl, [p 'sume'], 'simulink/Math Operations/Sum', [240 y+25 260 y+45], 'Inputs', '+-');
B(mdl, [p 'rele'], 'simulink/Discontinuities/Relay', [300 y+20 340 y+50], 'OnSwitchValue', 'eps', 'OffSwitchValue', '-eps', ...
    'OnOutputValue', 'd_M2pos', 'OffOutputValue', '-d_M2pos', 'ZeroCross', 'off');
B(mdl, [p 'sat'], 'simulink/Discontinuities/Saturation', [500 y+20 540 y+50], 'UpperLimit', '255', 'LowerLimit', '-255', 'ZeroCross', 'off');
planta(mdl, p, 'M2', 590, y);
encoder(mdl, p, 800, y + 120, false);
L(mdl, [p 'ref/1'], [p 'zohr/1']); L(mdl, [p 'zohr/1'], [p 'sume/1']); L(mdl, [p 'sume/1'], [p 'rele/1']);
L(mdl, [p 'rele/1'], [p 'sat/1']); L(mdl, [p 'sat/1'], [p 'planta/1']); L(mdl, [p 'planta/2'], [p 'quant/1']);
L(mdl, [p 'zohy/1'], [p 'sume/2']);
salidas(mdl, p, y, {'r(t)', 'y', 'u'}, {[p 'zohr/1'], [p 'zohy/1'], [p 'sat/1']});
end
