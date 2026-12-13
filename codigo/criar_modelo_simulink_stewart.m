function mdl = criar_modelo_simulink_stewart(pasta)
% CRIAR_MODELO_SIMULINK_STEWART  Monta (por codigo) o modelo stewart_EL.slx
% com a cadeia pedida no v2 e o diagrama do quadro do professor:
%
%  [Trajetoria X,Xd,Xdd] -> [Cinematica Inversa] -> [Controlador] ->
%  [Dinamica Euler-Lagrange: (M Jphi'; Jphi 0)(q_dd;lambda) = b] ->
%  [Integrador: q_dd -> q_d (CI q_d0)] -> [Integrador: q_d -> q (CI q0)]
%   ^ q e q_d realimentam o Controlador e a Dinamica.
%
% Scopes: pernas (referencia x obtida), erro, forcas, pose, lambda e Phi.
% Variaveis esperadas no workspace base: par, sl_X, sl_Xd, sl_Xdd, sl_T,
% q0, qd0 (o script rodar_stewart cria tudo).
if nargin < 1, pasta = fileparts(mfilename('fullpath')); end
mdl = 'stewart_EL';
if bdIsLoaded(mdl), close_system(mdl, 0); end
arq = fullfile(pasta, [mdl '.slx']);
if exist(arq, 'file'), delete(arq); end
new_system(mdl);
load_system(mdl);

set_param(mdl, 'Solver', 'ode4', 'FixedStep', '1e-3', 'StopTime', 'sl_T', ...
    'InitFcn', 'stewart_sl(''init'',par);', 'ReturnWorkspaceOutputs', 'on');

%% Fontes: planejamento de trajetoria (Cap. 5)
fw = 'simulink/Sources/From Workspace';
add_block(fw, [mdl '/Trajetoria X'],   'VariableName', 'sl_X',   'Position', [30 40 140 70]);
add_block(fw, [mdl '/Trajetoria Xd'],  'VariableName', 'sl_Xd',  'Position', [30 110 140 140]);
add_block(fw, [mdl '/Trajetoria Xdd'], 'VariableName', 'sl_Xdd', 'Position', [30 180 140 210]);
for nome = {'Trajetoria X', 'Trajetoria Xd', 'Trajetoria Xdd'}
    try, set_param([mdl '/' nome{1}], 'OutputAfterFinalValue', 'Holding final value'); catch, end
end

%% Blocos MATLAB Function
bloco_fcn(mdl, 'Cinematica Inversa', [220 60 360 200], sprintf([ ...
    'function [Lref, dLref, ddLref] = cinematica_inversa(X, dX, ddX)\n' ...
    '%% Cap. 2/3: s_i = p + R*P_i - B_i ; L_i = ||s_i|| ; derivadas analiticas\n' ...
    'coder.extrinsic(''stewart_sl'');\n' ...
    'Lref = zeros(6,1); dLref = zeros(6,1); ddLref = zeros(6,1);\n' ...
    '[Lref, dLref, ddLref] = stewart_sl(''ci'', X, dX, ddX);\n']));

bloco_fcn(mdl, 'Controlador', [440 60 590 250], sprintf([ ...
    'function F = controlador(Lref, dLref, ddLref, q, dq)\n' ...
    '%% Torque calculado: a = Lref_dd + Kd*e_d + Kp*e ; F = dinamica inversa EL\n' ...
    'coder.extrinsic(''stewart_sl'');\n' ...
    'F = zeros(6,1);\n' ...
    'F = stewart_sl(''ctrl'', Lref, dLref, ddLref, q, dq);\n']));

bloco_fcn(mdl, 'Dinamica Euler-Lagrange', [670 80 830 200], sprintf([ ...
    'function [ddq, lambda] = dinamica_EL(F, q, dq)\n' ...
    '%% [M Jphi''; Jphi 0]*[ddq; lambda] = [tau-H1-H2-D-G ; -Jphi_d*dq]  (quadro)\n' ...
    'coder.extrinsic(''stewart_sl'');\n' ...
    'ddq = zeros(12,1); lambda = zeros(6,1);\n' ...
    '[ddq, lambda] = stewart_sl(''din'', F, q, dq);\n']));

bloco_fcn(mdl, 'Termos Dinamicos', [900 300 1040 380], sprintf([ ...
    'function T = termos(q, dq, ddq)\n' ...
    '%% colunas: inercial, centrifugo, Coriolis, atrito, gravitacional [N]\n' ...
    'coder.extrinsic(''stewart_sl'');\n' ...
    'T = zeros(6,5);\n' ...
    'T = stewart_sl(''termos'', q, dq, ddq);\n']));

bloco_fcn(mdl, 'Restricoes Phi', [1100 420 1220 480], sprintf([ ...
    'function Phi = restricoes(q, dq)\n' ...
    '%% Phi_i = 1/2(s_i''*s_i - L_i^2), i = 1..6 (deve ficar ~0)\n' ...
    'coder.extrinsic(''stewart_sl'');\n' ...
    'Phi = zeros(6,1);\n' ...
    'Phi = stewart_sl(''phi'', q, dq);\n']));

%% Integradores (diagrama do quadro)
add_block('simulink/Continuous/Integrator', [mdl '/Integrador dq'], ...
    'InitialCondition', 'qd0', 'Position', [900 95 940 135]);
add_block('simulink/Continuous/Integrator', [mdl '/Integrador q'], ...
    'InitialCondition', 'q0', 'Position', [1000 95 1040 135]);
add_block('simulink/Signal Routing/Demux', [mdl '/Separa q'], ...
    'Outputs', '[6 6]', 'Position', [1110 85 1115 145]);
add_block('simulink/Math Operations/Sum', [mdl '/Erro'], ...
    'Inputs', '+-', 'Position', [1260 180 1280 200]);

%% Scopes e gravacao
scope(mdl, 'Scope Pernas (ref x obtido)', 2, [1340 60 1380 110]);
scope(mdl, 'Scope Erro das pernas',       1, [1340 170 1380 210]);
scope(mdl, 'Scope Forcas F',              1, [700 280 740 320]);
scope(mdl, 'Scope Pose (ref x obtida)',   2, [1340 250 1380 300]);
scope(mdl, 'Scope Lambda',                1, [900 210 940 250]);
scope(mdl, 'Scope Phi',                   1, [1300 430 1340 470]);
grava(mdl, 'sl_q',      [1100 20 1160 40]);
grava(mdl, 'sl_dq',     [1000 20 1060 40]);
grava(mdl, 'sl_F',      [700 350 760 370]);
grava(mdl, 'sl_Lref',   [440 290 500 310]);
grava(mdl, 'sl_lambda', [1000 210 1060 230]);
grava(mdl, 'sl_termos', [1100 330 1160 350]);
grava(mdl, 'sl_Phi',    [1300 490 1360 510]);
grava(mdl, 'sl_ddq',    [900 160 960 180]);

%% Ligacoes
L = @(a, b) add_line(mdl, a, b, 'autorouting', 'on');
L('Trajetoria X/1',   'Cinematica Inversa/1');
L('Trajetoria Xd/1',  'Cinematica Inversa/2');
L('Trajetoria Xdd/1', 'Cinematica Inversa/3');
L('Cinematica Inversa/1', 'Controlador/1');
L('Cinematica Inversa/2', 'Controlador/2');
L('Cinematica Inversa/3', 'Controlador/3');
L('Controlador/1', 'Dinamica Euler-Lagrange/1');
L('Dinamica Euler-Lagrange/1', 'Integrador dq/1');
L('Integrador dq/1', 'Integrador q/1');
% realimentacao de q e q_d
L('Integrador q/1',  'Controlador/4');
L('Integrador dq/1', 'Controlador/5');
L('Integrador q/1',  'Dinamica Euler-Lagrange/2');
L('Integrador dq/1', 'Dinamica Euler-Lagrange/3');
L('Integrador q/1',  'Separa q/1');
% termos dinamicos e restricoes
L('Integrador q/1',  'Termos Dinamicos/1');
L('Integrador dq/1', 'Termos Dinamicos/2');
L('Dinamica Euler-Lagrange/1', 'Termos Dinamicos/3');
L('Integrador q/1',  'Restricoes Phi/1');
L('Integrador dq/1', 'Restricoes Phi/2');
% scopes
L('Cinematica Inversa/1', 'Scope Pernas (ref x obtido)/1');
L('Separa q/2',           'Scope Pernas (ref x obtido)/2');
L('Cinematica Inversa/1', 'Erro/1');
L('Separa q/2',           'Erro/2');
L('Erro/1',               'Scope Erro das pernas/1');
L('Controlador/1',        'Scope Forcas F/1');
L('Trajetoria X/1',       'Scope Pose (ref x obtida)/1');
L('Separa q/1',           'Scope Pose (ref x obtida)/2');
L('Dinamica Euler-Lagrange/2', 'Scope Lambda/1');
L('Restricoes Phi/1',     'Scope Phi/1');
% gravacao
L('Integrador q/1',  'sl_q/1');
L('Integrador dq/1', 'sl_dq/1');
L('Controlador/1',   'sl_F/1');
L('Cinematica Inversa/1', 'sl_Lref/1');
L('Dinamica Euler-Lagrange/2', 'sl_lambda/1');
L('Termos Dinamicos/1', 'sl_termos/1');
L('Restricoes Phi/1', 'sl_Phi/1');
L('Dinamica Euler-Lagrange/1', 'sl_ddq/1');

try
    nota = Simulink.Annotation([mdl '/nota'], ...
        ['Plataforma de Stewart 6-UPS - Euler-Lagrange com multiplicadores de Lagrange. ' ...
         'q = [x y z phi theta psi L1..L6] (12), 6 restricoes Phi_i = 1/2(s_i''s_i - L_i^2) = 0 -> 6 GDL. ' ...
         'Planejamento -> Cinematica Inversa -> Controlador -> Dinamica -> Integradores.']);
    nota.Position = [30 520 900 560];
catch
end
save_system(mdl, arq);
fprintf('Modelo criado: %s\n', arq);
end

function bloco_fcn(mdl, nome, pos, codigo)
blk = [mdl '/' nome];
add_block('simulink/User-Defined Functions/MATLAB Function', blk, 'Position', pos);
rt = sfroot;
ch = rt.find('-isa', 'Stateflow.EMChart', 'Path', blk);
ch.Script = codigo;
end

function scope(mdl, nome, n, pos)
blk = [mdl '/' nome];
add_block('simulink/Sinks/Scope', blk, 'Position', pos);
try, set_param(blk, 'NumInputPorts', num2str(n)); catch, end
end

function grava(mdl, var, pos)
add_block('simulink/Sinks/To Workspace', [mdl '/' var], 'VariableName', var, ...
    'SaveFormat', 'Structure With Time', 'Position', pos);
end
