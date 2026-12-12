function crear_modelo_plantas()
% CREAR_MODELO_PLANTAS  Arma modelos\Plantas_Motores.slx: los 3 motores como diagrama de bloques
% (driver -> circuito de armadura -> par -> mecanica con friccion), cada uno con su prueba de escalon.
% Parametros en el Model Workspace (M1_R, M1_K, ...). Solo crea y guarda; no simula.
raiz = fileparts(fileparts(mfilename('fullpath')));
P = plantas_motores(); S = load(fullfile(raiz,'datos','ripple_M3.mat')); P.M3.ripple = S.ripple_M3;
mdl = 'Plantas_Motores'; arch = fullfile(raiz,'modelos',[mdl '.slx']);
if bdIsLoaded(mdl), close_system(mdl, 0); end
if exist(arch,'file'), delete(arch); end
new_system(mdl); load_system(mdl);
set_param(mdl, 'Solver','ode23t', 'StopTime','2', 'MaxStep','1e-3', 'RelTol','1e-4');
mw = get_param(mdl,'ModelWorkspace');
mw.assignin('L_arm', P.L);
nombres = {'M1','M2','M3'}; escalon = [200 210 210];
for q = 1:3
    m = nombres{q}; M = P.(m);
    for c = {'R','K','J','B','Tf','Vs','Rs','dD'}, mw.assignin([m '_' c{1}], M.(c{1})); end
    rip = 0; if isfield(M,'ripple'), rip = M.ripple; end
    mw.assignin([m '_rip'], rip);
    sub = [mdl '/' m];
    y0 = 60 + (q-1)*170;
    add_block('simulink/Ports & Subsystems/Subsystem', sub, 'Position', [300 y0 420 y0+90]);
    delete_line(sub, 'In1/1', 'Out1/1'); delete_block([sub '/In1']); delete_block([sub '/Out1']);
    B = @(tipo, nom, pos, varargin) add_block(tipo, [sub '/' nom], 'Position', pos, 'ShowName', 'off', varargin{:});
    B('simulink/Sources/In1', 'u', [20 100 50 114]);
    B('simulink/Discontinuities/Saturation', 'sat', [80 95 110 119], 'UpperLimit','255','LowerLimit','-255','ZeroCross','off');
    B('simulink/Math Operations/Gain', 'aD', [140 95 170 119], 'Gain','1/255');
    B('simulink/Signal Routing/Mux', 'muxD', [200 90 205 130], 'Inputs','2');
    if strcmp(M.driver,'DRV8833')
        expr = sprintf('u(1)*%s_Vs - u(1)^2*%s_Rs*u(2)', m, m);
    else
        expr = sprintf('(abs(u(1))>=0.999)*u(1)*%s_Vs + (abs(u(1))<0.999)*(abs(u(1))>%s_dD)*(abs(u(1))-%s_dD)*u(1)/(abs(u(1))+1e-12)*%s_Vs', m, m, m, m);
    end
    B('simulink/User-Defined Functions/Fcn', 'driver', [230 95 330 125], 'Expr', expr);
    B('simulink/Math Operations/Sum', 'sumV', [370 95 390 135], 'Inputs','+--');
    B('simulink/Math Operations/Gain', 'invL', [420 100 450 130], 'Gain','1/L_arm');
    B('simulink/Continuous/Integrator', 'int_i', [480 100 510 130]);
    B('simulink/Math Operations/Gain', 'Ra', [420 170 450 200], 'Gain',[m '_R'], 'Orientation','left');
    B('simulink/Math Operations/Gain', 'Km', [550 100 580 130], 'Gain',[m '_K']);
    B('simulink/Math Operations/Sum', 'sumT', [620 95 640 135], 'Inputs','+--');
    B('simulink/Math Operations/Gain', 'invJ', [670 100 700 130], 'Gain',['1/' m '_J']);
    B('simulink/Continuous/Integrator', 'int_w', [730 100 760 130]);
    B('simulink/Continuous/Integrator', 'int_th', [800 100 830 130]);
    B('simulink/Math Operations/Gain', 'Bv', [670 170 700 200], 'Gain',[m '_B'], 'Orientation','left');
    B('simulink/Math Operations/Gain', 'Ke', [470 230 500 260], 'Gain',[m '_K'], 'Orientation','left');
    B('simulink/Signal Routing/Mux', 'muxF', [760 270 765 310], 'Inputs','2', 'Orientation','left');
    B('simulink/User-Defined Functions/Fcn', 'friccion', [640 275 740 305], 'Orientation','left', ...
        'Expr', sprintf('%s_Tf*(1+%s_rip*sin(0.48*u(2)))*tanh(u(1)/2)', m, m));
    B('simulink/Sinks/Out1', 'w', [880 100 910 114]);
    B('simulink/Sinks/Out1', 'th', [880 150 910 164]);
    B('simulink/Sinks/Out1', 'i', [880 200 910 214]);
    set_param([sub '/w'], 'Port','1'); set_param([sub '/th'], 'Port','2'); set_param([sub '/i'], 'Port','3');
    L = @(a, b) add_line(sub, a, b, 'autorouting','on');
    L('u/1','sat/1'); L('sat/1','aD/1'); L('aD/1','muxD/1'); L('muxD/1','driver/1'); L('driver/1','sumV/1');
    L('sumV/1','invL/1'); L('invL/1','int_i/1'); L('int_i/1','Km/1'); L('int_i/1','Ra/1'); L('Ra/1','sumV/2');
    L('int_i/1','muxD/2'); L('Km/1','sumT/1'); L('sumT/1','invJ/1'); L('invJ/1','int_w/1'); L('int_w/1','int_th/1');
    L('int_w/1','Bv/1'); L('Bv/1','sumT/2'); L('int_w/1','Ke/1'); L('Ke/1','sumV/3');
    L('int_w/1','muxF/1'); L('int_th/1','muxF/2'); L('muxF/1','friccion/1'); L('friccion/1','sumT/3');
    L('int_w/1','w/1'); L('int_th/1','th/1'); L('int_i/1','i/1');
    set_param(sub, 'Name', m);  % titulo visible del subsistema
    set_param(sub, 'ShowName', 'on');
    % --- prueba de escalon en lazo abierto ---
    add_block('simulink/Sources/Step', [mdl '/esc_' m], 'Position', [140 y0+30 170 y0+60], 'ShowName','off', ...
        'Time','0.3', 'After', num2str(escalon(q)));
    add_block('simulink/Sinks/To Workspace', [mdl '/w_' m], 'Position', [500 y0 570 y0+20], 'ShowName','off', ...
        'VariableName', ['w_' m], 'SaveFormat','Timeseries');
    add_block('simulink/Sinks/Scope', [mdl '/scope_' m], 'Position', [500 y0+40 530 y0+70], 'ShowName','off');
    add_line(mdl, ['esc_' m '/1'], [m '/1']); add_line(mdl, [m '/1'], ['w_' m '/1']); add_line(mdl, [m '/1'], ['scope_' m '/1']);
    note = Simulink.Annotation([mdl '/' sprintf('Motor %s (%s): escalon de duty %d', M.nombre, M.driver, escalon(q))]);
    note.Position = [140 y0-25 520 y0-10];
end
save_system(mdl, arch);
fprintf('Creado %s\n', arch);
end
