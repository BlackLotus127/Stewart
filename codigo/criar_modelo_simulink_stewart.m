function mdl = criar_modelo_simulink_stewart(pasta, versao)
% CRIAR_MODELO_SIMULINK_STEWART  Monta (por codigo) o modelo stewart_EL.slx
% com a cadeia do v2 e o diagrama do quadro do professor:
%
%  [Clock] -> [Planejamento de Trajetoria] -> [Cinematica Inversa] -> [Controlador] ->
%  [Dinamica Euler-Lagrange: (M Jphi'; Jphi 0)(q_dd; lambda) = b] ->
%  [Integrador q_dd -> q_d (CI qd0)] -> [Integrador q_d -> q (CI q0)]
%
% Organizacao do diagrama:
%  - linha de cima: a cadeia principal, da esquerda para a direita;
%  - realimentacao de q e q_d por blocos Goto/From ([q], [dq]), sem
%    linhas cruzando o diagrama;
%  - linha de baixo: scopes (pernas, erro, pose, forcas, lambda), bloco de
%    Cinematica Direta (pernas medidas -> pose) e bloco de Dinamica Inversa
%    (forca calculada na trajetoria desejada, comparada com o controlador);
%  - subsistema "Registro e Analise": termos da dinamica, Phi e gravacao.
%
% TODAS as contas ficam dentro dos blocos MATLAB Function (codigo completo
% em cada bloco, montado por stewart_codigo_blocos). Do MATLAB vem apenas:
%   par      - struct de parametros CONSTANTES (geometria, massas, ganhos,
%              superficie), lida como "Parameter" pelos blocos
%   q0, qd0  - condicoes iniciais dos integradores
% (o app_stewart_dinamica prepara tudo e chama este gerador so quando
% o .slx nao existe ou pelo botao "Recriar modelo").
if nargin < 1, pasta = fileparts(mfilename('fullpath')); end
if nargin < 2, versao = ''; end
mdl = 'stewart_EL';
if bdIsLoaded(mdl), close_system(mdl, 0); end
arq = fullfile(pasta, [mdl '.slx']);
if exist(arq, 'file'), delete(arq); end
new_system(mdl);
load_system(mdl);
set_param(mdl, 'Solver', 'ode4', 'FixedStep', '1e-3', 'StopTime', 'par.traj.Ttotal', ...
    'ReturnWorkspaceOutputs', 'on');
cod = stewart_codigo_blocos();

%% ===================== CADEIA PRINCIPAL =====================
y0 = 120;   % portas alinhadas em y0+20, y0+60, y0+100
add_block('simulink/Sources/Clock', [mdl '/Tempo'], 'Position', [30 y0+45 60 y0+75]);
bloco_fcn(mdl, 'Planejamento de Trajetoria', [100 y0 210 y0+120], cod.planejamento);
liga(mdl, 'Tempo/1', 'Planejamento de Trajetoria/1');
bloco_fcn(mdl, 'Cinematica Inversa', [250 y0 380 y0+120], cod.cinematica_inversa);
bloco_fcn(mdl, 'Controlador', [470 y0 620 y0+200], cod.controlador);          % entradas em +20..+180
bloco_fcn(mdl, 'Dinamica Euler-Lagrange', [720 y0+80 880 y0+200], cod.dinamica_EL); % entradas +100,+140,+180
add_block('simulink/Continuous/Integrator', [mdl '/Integrador dq'], ...
    'InitialCondition', 'qd0', 'Position', [960 y0+90 1000 y0+130]);
add_block('simulink/Continuous/Integrator', [mdl '/Integrador q'], ...
    'InitialCondition', 'q0', 'Position', [1080 y0+90 1120 y0+130]);

for k = 1:3, liga(mdl, ['Planejamento de Trajetoria/' num2str(k)], ['Cinematica Inversa/' num2str(k)]); end
for k = 1:3, liga(mdl, ['Cinematica Inversa/' num2str(k)], ['Controlador/' num2str(k)]); end
liga(mdl, 'Controlador/1', 'Dinamica Euler-Lagrange/1');
liga(mdl, 'Dinamica Euler-Lagrange/1', 'Integrador dq/1');
liga(mdl, 'Integrador dq/1', 'Integrador q/1');

% Goto: sinais usados em outros pontos do diagrama
vai(mdl, 'Xref',   [130 y0+150 180 y0+170],   'Planejamento de Trajetoria/1');
vai(mdl, 'Lref',   [280 y0+150 330 y0+170],   'Cinematica Inversa/1');
vai(mdl, 'F',      [650 y0+225 700 y0+245],   'Controlador/1');
vai(mdl, 'ddq',    [920 y0+40 970 y0+60],     'Dinamica Euler-Lagrange/1');
vai(mdl, 'lambda', [920 y0+160 970 y0+180],   'Dinamica Euler-Lagrange/2');
vai(mdl, 'dq',     [1040 y0+160 1090 y0+180], 'Integrador dq/1');
vai(mdl, 'q',      [1170 y0+100 1220 y0+120], 'Integrador q/1');

% From: realimentacao de q e q_d junto das entradas que precisam
vem(mdl, 'q',  'q_ctrl',  [400 y0+130 440 y0+150], 'Controlador/4');
vem(mdl, 'dq', 'dq_ctrl', [400 y0+170 440 y0+190], 'Controlador/5');
vem(mdl, 'q',  'q_din',   [650 y0+130 690 y0+150], 'Dinamica Euler-Lagrange/2');
vem(mdl, 'dq', 'dq_din',  [650 y0+170 690 y0+190], 'Dinamica Euler-Lagrange/3');

%% ===================== SCOPES, CINEMATICA DIRETA E DINAMICA INVERSA =====================
y2 = 470;
vai(mdl, 'dXref',  [130 y0+180 180 y0+200], 'Planejamento de Trajetoria/2');
vai(mdl, 'ddXref', [130 y0+210 180 y0+230], 'Planejamento de Trajetoria/3');
add_block('simulink/Signal Routing/Demux', [mdl '/Separa q'], 'Outputs', '[6 6]', ...
    'Position', [140 y2 145 y2+60]);
vem(mdl, 'q', 'q_scope', [60 y2+20 100 y2+40], 'Separa q/1');
add_block('simulink/Sinks/Terminator', [mdl '/Term X'], 'ShowName', 'off', 'Position', [190 y2-5 205 y2+10]);
liga(mdl, 'Separa q/1', 'Term X/1');

vem(mdl, 'Lref', 'Lref_s1', [220 y2-50 260 y2-30], '');
scope(mdl, 'Pernas L (ref x obtido)', 2, [320 y2-50 360 y2+10]);
liga(mdl, 'Lref_s1/1', 'Pernas L (ref x obtido)/1');
liga(mdl, 'Separa q/2', 'Pernas L (ref x obtido)/2');

vem(mdl, 'Lref', 'Lref_s2', [220 y2+60 260 y2+80], '');
add_block('simulink/Math Operations/Sum', [mdl '/Erro'], 'Inputs', '+-', ...
    'Position', [320 y2+65 340 y2+85]);
liga(mdl, 'Lref_s2/1', 'Erro/1');
liga(mdl, 'Separa q/2', 'Erro/2');
scope(mdl, 'Erro das pernas', 1, [400 y2+60 440 y2+90]);
liga(mdl, 'Erro/1', 'Erro das pernas/1');

% Velocidade e aceleracao das pernas: desejado (cin. inversa) x obtido (integradores)
vai(mdl, 'dLref',  [280 y0+180 330 y0+200], 'Cinematica Inversa/2');
vai(mdl, 'ddLref', [280 y0+210 330 y0+230], 'Cinematica Inversa/3');
vel = {'dq', 'dLref', 'Velocidade pernas (ref x obtido)', 140;
       'ddq', 'ddLref', 'Aceleracao pernas (ref x obtido)', 250};
for k = 1:2
    yy = y2 + vel{k,4};
    dmx = ['Separa ' vel{k,1}];
    add_block('simulink/Signal Routing/Demux', [mdl '/' dmx], 'Outputs', '[6 6]', ...
        'Position', [140 yy 145 yy+60]);
    vem(mdl, vel{k,1}, [vel{k,1} '_sv'], [60 yy+20 100 yy+40], [dmx '/1']);
    add_block('simulink/Sinks/Terminator', [mdl '/Term ' vel{k,1}], 'ShowName', 'off', ...
        'Position', [190 yy-5 205 yy+10]);
    liga(mdl, [dmx '/1'], ['Term ' vel{k,1} '/1']);
    vem(mdl, vel{k,2}, [vel{k,2} '_sv'], [240 yy+5 280 yy+25], '');
    scope(mdl, vel{k,3}, 2, [340 yy 380 yy+60]);
    liga(mdl, [vel{k,2} '_sv/1'], [vel{k,3} '/1']);
    liga(mdl, [dmx '/2'], [vel{k,3} '/2']);
end

% Cinematica direta: pernas medidas (L) -> pose do disco (Newton-Raphson)
bloco_fcn(mdl, 'Cinematica Direta', [500 y2+130 630 y2+190], cod.cinematica_direta);
liga(mdl, 'Separa q/2', 'Cinematica Direta/1');
add_block('simulink/Sinks/Terminator', [mdl '/Term residuo'], 'ShowName', 'off', 'Position', [670 y2+170 685 y2+185]);
liga(mdl, 'Cinematica Direta/2', 'Term residuo/1');
vai(mdl, 'Xcd', [670 y2+140 720 y2+160], 'Cinematica Direta/1');
vem(mdl, 'Xref', 'Xref_s', [520 y2-50 560 y2-30], '');
vem(mdl, 'Xcd', 'Xcd_s', [520 y2-20 560 y2], '');
scope(mdl, 'Pose (ref x cin. direta)', 2, [620 y2-50 660 y2+10]);
liga(mdl, 'Xref_s/1', 'Pose (ref x cin. direta)/1');
liga(mdl, 'Xcd_s/1', 'Pose (ref x cin. direta)/2');

% Dinamica inversa na trajetoria desejada -> forca calculada
bloco_fcn(mdl, 'Dinamica Inversa (ref)', [820 y2+130 960 y2+230], cod.dinamica_inversa);
vem(mdl, 'Xref',   'Xref_di',   [760 y2+140 800 y2+160], 'Dinamica Inversa (ref)/1');
vem(mdl, 'dXref',  'dXref_di',  [760 y2+170 800 y2+190], 'Dinamica Inversa (ref)/2');
vem(mdl, 'ddXref', 'ddXref_di', [760 y2+200 800 y2+220], 'Dinamica Inversa (ref)/3');
vai(mdl, 'Fcalc', [1000 y2+145 1050 y2+165], 'Dinamica Inversa (ref)/1');
add_block('simulink/Sinks/Terminator', [mdl '/Term lambda ref'], 'ShowName', 'off', 'Position', [1000 y2+195 1015 y2+210]);
liga(mdl, 'Dinamica Inversa (ref)/2', 'Term lambda ref/1');

vem(mdl, 'F', 'F_s', [760 y2-50 800 y2-30], '');
vem(mdl, 'Fcalc', 'Fcalc_s', [760 y2-20 800 y2], '');
scope(mdl, 'Forcas (controlador x calculada)', 2, [860 y2-50 900 y2+10]);
liga(mdl, 'F_s/1', 'Forcas (controlador x calculada)/1');
liga(mdl, 'Fcalc_s/1', 'Forcas (controlador x calculada)/2');

vem(mdl, 'lambda', 'lambda_s', [760 y2+60 800 y2+80], '');
scope(mdl, 'Lambda', 1, [860 y2+55 900 y2+85]);
liga(mdl, 'lambda_s/1', 'Lambda/1');

%% ===================== REGISTRO E ANALISE =====================
reg = [mdl '/Registro e Analise'];
add_block('built-in/Subsystem', reg, 'Position', [1220 y2-40 1360 y2+230]);
entradas = {'q', 'dq', 'ddq', 'F', 'Lref', 'lambda', 'Fcalc', 'Xcd', 'Xref'};
for k = 1:numel(entradas)
    add_block('simulink/Sources/In1', [reg '/' entradas{k}], 'Position', [40 40+60*(k-1) 70 54+60*(k-1)]);
end
for k = 1:numel(entradas)
    vem(mdl, entradas{k}, [entradas{k} '_reg'], [1120 y2-35+30*(k-1) 1160 y2-15+30*(k-1)], ...
        ['Registro e Analise/' num2str(k)]);
end
bloco_fcn(reg, 'Termos Dinamicos', [220 60 360 160], cod.termos);
bloco_fcn(reg, 'Restricoes Phi', [220 230 360 300], cod.restricoes);
liga(reg, 'q/1', 'Termos Dinamicos/1'); liga(reg, 'dq/1', 'Termos Dinamicos/2'); liga(reg, 'ddq/1', 'Termos Dinamicos/3');
liga(reg, 'q/1', 'Restricoes Phi/1');   liga(reg, 'dq/1', 'Restricoes Phi/2');
grava(reg, 'sl_termos', [460 100 540 120], 'Termos Dinamicos/1');
grava(reg, 'sl_Phi',    [460 250 540 270], 'Restricoes Phi/1');
scope(reg, 'Phi (deve ficar ~0)', 1, [460 300 500 330]);
liga(reg, 'Restricoes Phi/1', 'Phi (deve ficar ~0)/1');
vars = {'sl_q', 'sl_dq', 'sl_ddq', 'sl_F', 'sl_Lref', 'sl_lambda', 'sl_Fcalc', 'sl_Xcd', 'sl_Xref'};
for k = 1:numel(vars)
    grava(reg, vars{k}, [620 40+60*(k-1) 700 60+60*(k-1)], [entradas{k} '/1']);
end

%% ===================== PLATAFORMA 3D (dentro do Simulink) =====================
% Subsistema Simscape Multibody: base, disco, 6 pernas, a SUPERFICIE da
% tarefa e a TRAJETORIA desejada. As juntas sao movidas pelo q que sai dos
% integradores; o Mechanics Explorer mostra o movimento ao simular.
vem(mdl, 'q', 'q_anim', [1120 y2+290 1160 y2+310], '');
tem3d = criar_visual_simscape(mdl, parametros_stewart(), [1220 y2+280 1360 y2+370], cod.pernas_3d);
if tem3d
    liga(mdl, 'q_anim/1', 'Plataforma 3D (Simscape)/1');
else
    add_block('simulink/Sinks/Terminator', [mdl '/Sem Simscape'], 'Position', [1220 y2+290 1240 y2+310]);
    liga(mdl, 'q_anim/1', 'Sem Simscape/1');
    fprintf(2, ['Plataforma 3D NAO montada (precisa do Simscape Multibody). ' ...
        'O resto do modelo (dinamica, controle, scopes) funciona normalmente.\n']);
end

% InitFcn: ao apertar Run direto no Simulink, garante par/q0/qd0 no
% Workspace e gera os arquivos 3D da superficie e da trajetoria escolhidas.
set_param(mdl, 'InitFcn', ['addpath(fileparts(get_param(bdroot, ''FileName''))); ' ...
    'stewart_init_modelo(bdroot);']);

%% Nota explicativa
try
    nota = Simulink.Annotation([mdl '/nota'], sprintf([ ...
        'Plataforma de Stewart 6-UPS - Euler-Lagrange com multiplicadores de Lagrange\n' ...
        'q = [x y z phi theta psi L1..L6] (12) ; 6 restricoes Phi_i = 1/2(s_i''s_i - L_i^2) = 0  ->  6 GDL\n' ...
        'Planejamento -> Cinematica Inversa -> Controlador -> Dinamica -> Integradores (q_dd -> q_d -> q)\n' ...
        'Linha de baixo: Cinematica Direta (L -> pose) e Dinamica Inversa na trajetoria desejada (forca calculada)\n' ...
        'Plataforma 3D (Simscape): o Mechanics Explorer abre ao simular e mostra a plataforma percorrendo a trajetoria (fita escura) na superficie']));
    nota.Position = [40 20 900 80];
catch
end
set_param(mdl, 'Description', versao);
save_system(mdl, arq);
fprintf('Modelo criado: %s\n', arq);
end

%% ---------------- funcoes auxiliares ----------------
function bloco_fcn(sis, nome, pos, codigo)
blk = [sis '/' nome];
add_block('simulink/User-Defined Functions/MATLAB Function', blk, 'Position', pos);
rt = sfroot;
ch = rt.find('-isa', 'Stateflow.EMChart', 'Path', blk);
ch.Script = codigo;
% "par" nao e porta de entrada: e parametro constante lido do workspace
d = ch.find('-isa', 'Stateflow.Data', 'Name', 'par');
if ~isempty(d)
    d.Scope = 'Parameter';
    try, d.Tunable = false; catch, end
end
end

function liga(sis, a, b)
add_line(sis, a, b, 'autorouting', 'on');
end

function vai(mdl, tag, pos, origem)
nome = ['Goto ' tag];
add_block('simulink/Signal Routing/Goto', [mdl '/' nome], 'GotoTag', tag, ...
    'ShowName', 'off', 'Position', pos);
liga(mdl, origem, [nome '/1']);
end

function vem(sis, tag, nome, pos, destino)
add_block('simulink/Signal Routing/From', [sis '/' nome], 'GotoTag', tag, ...
    'ShowName', 'off', 'Position', pos);
if ~isempty(destino), liga(sis, [nome '/1'], destino); end
end

function scope(sis, nome, n, pos)
blk = [sis '/' nome];
add_block('simulink/Sinks/Scope', blk, 'Position', pos);
try, set_param(blk, 'NumInputPorts', num2str(n)); catch, end
end

function grava(sis, var, pos, origem)
add_block('simulink/Sinks/To Workspace', [sis '/' var], 'VariableName', var, ...
    'SaveFormat', 'Structure With Time', 'Position', pos);
liga(sis, origem, [var '/1']);
end
