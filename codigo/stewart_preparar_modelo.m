function msg = stewart_preparar_modelo(recriar)
% STEWART_PREPARAR_MODELO  Carrega o modelo stewart_EL.slx.
%   stewart_preparar_modelo()      -> usa o .slx que ja existe na pasta
%                                     (so cria se ele ainda nao existir)
%   stewart_preparar_modelo(true)  -> recria o .slx a partir do codigo de blocos/
%   stewart_preparar_modelo('versao') -> so devolve a versao esperada do modelo
% O .slx pronto e o arquivo oficial do modelo: depois de conferido, ele
% nao e mais gerado de novo (a nao ser pelo botao "Recriar modelo").
%
% ---------------- TEORIA E METODO USADOS ----------------
% TEORIA : monta no Simulink o diagrama de blocos do quadro (planejamento,
%          cin. inversa, controlador, dinamica direta, integradores, cin.
%          direta, dinamica inversa, termos, residuos) - orientacoes do professor.
% METODO : gera o .slx por codigo (add_block/add_line).
% ---------------------------------------------------------
persistent tentou3d
if nargin < 1, recriar = false; end
% versao do diagrama: se o .slx foi gerado por uma versao anterior do
% gerador (ex.: sem a superficie no 3D), ele e atualizado uma unica vez
versao = 'stewart_EL v15 (controlador PD na pose (PDF 7.2); 4 leis de movimento; derivadas analiticas da trajetoria)';
if ischar(recriar) && strcmp(recriar, 'versao'), msg = versao; return; end   % usado pelo InitFcn
pasta = fileparts(mfilename('fullpath'));
arq = fullfile(pasta, 'stewart_EL.slx');
msg = '';
if recriar || ~exist(arq, 'file')
    if bdIsLoaded('stewart_EL'), close_system('stewart_EL', 0); end
    criar_modelo_simulink_stewart(pasta, versao);
    msg = 'Modelo stewart_EL.slx criado a partir do codigo de blocos/.';
else
    info_slx = dir(arq);
    info_blk = dir(fullfile(pasta, 'blocos', '*.m'));
    if any([info_blk.datenum] > info_slx.datenum + 1/24)
        msg = ['Aviso: ha arquivos em blocos/ mais novos que stewart_EL.slx. ' ...
               'Se voce mudou as contas, use "Recriar modelo".'];
    end
end
if ~bdIsLoaded('stewart_EL')
    try
        load_system(arq);
    catch ME
        % ex.: .slx salvo numa versao MAIS NOVA do MATLAB que a deste PC
        warning('stewart:slx', 'Nao foi possivel abrir stewart_EL.slx (%s). Recriando a partir do codigo.', ME.message);
        criar_modelo_simulink_stewart(pasta, versao);
        msg = 'stewart_EL.slx nao abria nesta versao do MATLAB: recriado a partir do codigo de blocos/.';
        load_system(arq);
    end
end
if ~strcmp(get_param('stewart_EL', 'Description'), versao)
    close_system('stewart_EL', 0);
    criar_modelo_simulink_stewart(pasta, versao);
    load_system(arq);
    msg = 'stewart_EL.slx era de uma versao anterior do projeto: recriado com a versao atual (dinamica das pernas e referenciais).';
end
% modelo salvo sem a plataforma 3D, mas o Simscape Multibody existe aqui:
% monta de novo uma vez para incluir a plataforma
if isempty(tentou3d) && getSimulinkBlockHandle('stewart_EL/Plataforma 3D (Simscape)') <= 0 && exist('sm_lib', 'file') == 4
    tentou3d = true;   % so uma tentativa por sessao
    close_system('stewart_EL', 0);
    criar_modelo_simulink_stewart(pasta, versao);
    load_system(arq);
    if getSimulinkBlockHandle('stewart_EL/Plataforma 3D (Simscape)') > 0
        msg = 'Plataforma 3D (Simscape) adicionada ao stewart_EL.slx.';
    end
end
end

%% ======================================================================
%% Montagem do modelo por codigo (antes criar_modelo_simulink_stewart.m)
%% ======================================================================
function mdl = criar_modelo_simulink_stewart(pasta, versao)
% CRIAR_MODELO_SIMULINK_STEWART  Monta (por codigo) o modelo stewart_EL.slx
% com a cadeia do v2 e o diagrama do quadro do professor:
%
%  [Clock] -> [Planejamento de Trajetoria] -> [Controlador (PD na pose, PDF 7.2)] ->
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
% controlador (PDF 7.2): PD no erro da pose -> recebe a pose desejada do planejamento
vem(mdl, 'Xref',   'Xref_ctrl',   [410 y0+7 450 y0+27],  'Controlador/1');
vem(mdl, 'dXref',  'dXref_ctrl',  [410 y0+40 450 y0+60], 'Controlador/2');
vem(mdl, 'ddXref', 'ddXref_ctrl', [410 y0+73 450 y0+93], 'Controlador/3');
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

% Cinematica direta diferencial (Cap. 3): X_d = J^-1 * L_d medido -> integrador -> pose do disco
bloco_fcn(mdl, 'Cinematica Direta', [500 y2+130 630 y2+190], cod.cinematica_direta);
add_block('simulink/Continuous/Integrator', [mdl '/Integrador cin. direta'], ...
    'InitialCondition', 'q0(1:6)', 'Position', [670 y2+140 700 y2+180]);
liga(mdl, 'Cinematica Direta/1', 'Integrador cin. direta/1');
liga(mdl, 'Integrador cin. direta/1', 'Cinematica Direta/1');
vem(mdl, 'dq', 'dq_cd', [440 y2+165 480 y2+185], 'Cinematica Direta/2');
vai(mdl, 'Xcd', [730 y2+150 780 y2+170], 'Integrador cin. direta/1');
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
liga(reg, 'q/1', 'Restricoes Phi/1');   liga(reg, 'dq/1', 'Restricoes Phi/2');   liga(reg, 'ddq/1', 'Restricoes Phi/3');
grava(reg, 'sl_termos', [460 100 540 120], 'Termos Dinamicos/1');
grava(reg, 'sl_Phi',    [460 250 540 270], 'Restricoes Phi/1');
scope(reg, 'Residuos de fechamento (~0)', 1, [460 300 500 330]);
liga(reg, 'Restricoes Phi/1', 'Residuos de fechamento (~0)/1');
bloco_fcn(reg, 'Singularidade', [220 380 360 430], cod.singularidade);     % PDF 6.3
liga(reg, 'q/1', 'Singularidade/1');
grava(reg, 'sl_sing', [460 385 540 405], 'Singularidade/1');
scope(reg, 'Singularidade (sigma_min, cond, cos theta)', 1, [460 430 500 460]);
liga(reg, 'Singularidade/1', 'Singularidade (sigma_min, cond, cos theta)/1');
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
    fprintf(2, ['Plataforma 3D NAO montada (motivo na mensagem acima). ' ...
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
        'q = [x y z phi theta psi L1..L6] (12) ; 6 restricoes Phi_i = ||s_i|| - L_i = 0  ->  6 GDL\n' ...
        'Planejamento -> Controlador (PD na pose) -> Dinamica -> Integradores (q_dd -> q_d -> q); Cin. Inversa -> L_ref (scopes)\n' ...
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

%% ======================================================================
%% Plataforma 3D em Simscape Multibody (antes criar_visual_simscape.m)
%% ======================================================================
function ok = criar_visual_simscape(mdl, par, pos, codigo_pernas)
% CRIAR_VISUAL_SIMSCAPE  Monta, dentro do modelo Simulink, a plataforma 3D
% em Simscape Multibody (subsistema "Plataforma 3D (Simscape)"). Ao rodar a
% simulacao o Mechanics Explorer abre e mostra a plataforma se movendo.
%
% E so VISUALIZACAO: todas as juntas tem movimento IMPOSTO pelos sinais do
% Simulink (q que sai dos integradores). Nao ha dinamica do Simscape aqui;
% a dinamica continua sendo a de Euler-Lagrange do bloco do modelo.
%
%   disco:  World -> Px -> Py -> Pz -> Rz(psi) -> Ry(theta) -> Rx(phi) -> disco
%           (R = Rz*Ry*Rx, igual a bl_rotacao)
%   perna i: World -> B_i (giro fixo alfa0_i) -> Rev z (a_i) -> Rev y (b_i)
%           -> cilindro;  -> Prism z (L_i) -> haste + junta esferica
%   tarefa:  World -> superficie (STL, translucida) e trajetoria desejada
%           (STL, fita escura): a ponta vermelha da ferramenta percorre a fita
%
% Devolve ok = false (e apaga o subsistema) se algo falhar, por exemplo
% sem licenca do Simscape Multibody ou numa versao muito antiga.
ok = false;
sis = [mdl '/Plataforma 3D (Simscape)'];
try
    % testa carregando as bibliotecas de verdade (o teste de licenca
    % falha em algumas instalacoes, ex. MATLAB Online, mesmo com o produto)
    try
        load_system('sm_lib'); load_system('nesl_utility');
    catch ME
        v = ver; nomes = {v.Name};
        simsc = nomes(contains(nomes, 'Simscape'));
        if isempty(simsc), simsc = {'nenhum produto Simscape instalado'}; end
        fprintf(2, ['Simscape Multibody nao carregou (%s).\n' ...
            '   Produtos Simscape nesta instalacao: %s\n' ...
            '   Confira com o comando  ver  se aparece "Simscape Multibody".\n'], ...
            ME.message, strjoin(simsc, ', '));
        return;
    end
    add_block('built-in/Subsystem', sis, 'Position', pos);
    add_block('simulink/Sources/In1', [sis '/q'], 'Position', [20 300 50 314]);

    % --- ambiente: mundo, configuracao do mecanismo e do solver ---
    add_block('sm_lib/Frames and Transforms/World Frame', [sis '/Mundo'], 'Position', [120 60 160 100]);
    add_block('sm_lib/Utilities/Mechanism Configuration', [sis '/Mecanismo'], 'Position', [120 130 160 170]);
    add_block('nesl_utility/Solver Configuration', [sis '/Solver'], 'Position', [120 190 160 230]);
    setp([sis '/Solver'], 'UseLocalSolver', 'on', true);          % rede do Simscape discreta,
    setp([sis '/Solver'], 'LocalSolverSampleTime', '1e-3', true); % casa com o ode4 do modelo
    W = porta1([sis '/Mundo']);
    lp(sis, W, porta1([sis '/Mecanismo']));
    lp(sis, W, porta1([sis '/Solver']));

    % --- sinais: q -> 6 coordenadas do disco ; angulos das pernas ---
    add_block('simulink/Signal Routing/Demux', [sis '/Separa q'], 'Outputs', '[1 1 1 1 1 1 6]', ...
        'Position', [100 280 105 420]);
    add_line(sis, 'q/1', 'Separa q/1');
    add_block('simulink/Sinks/Terminator', [sis '/Term L'], 'Position', [140 405 155 420]);
    add_line(sis, 'Separa q/7', 'Term L/1');
    blk = [sis '/Angulos das pernas'];
    add_block('simulink/User-Defined Functions/MATLAB Function', blk, 'Position', [100 480 230 560]);
    rt = sfroot; ch = rt.find('-isa', 'Stateflow.EMChart', 'Path', blk);
    ch.Script = codigo_pernas;
    d = ch.find('-isa', 'Stateflow.Data', 'Name', 'par');
    if ~isempty(d), d.Scope = 'Parameter'; try, d.Tunable = false; catch, end, end
    add_line(sis, 'q/1', 'Angulos das pernas/1');
    nomesD = {'a', 'b', 'L'};
    for k = 1:3
        add_block('simulink/Signal Routing/Demux', [sis '/Separa ' nomesD{k}], 'Outputs', '6', ...
            'Position', [280 450+110*(k-1) 285 540+110*(k-1)]);
        add_line(sis, ['Angulos das pernas/' num2str(k)], ['Separa ' nomesD{k} '/1']);
    end

    cinza = [0.60 0.60 0.63]; azul = [0.25 0.45 0.85]; escuro = [0.20 0.20 0.20];
    laranja = [0.95 0.55 0.10]; amarelo = [1 0.85 0.1]; vermelho = [0.9 0.15 0.15];

    % --- base fixa ---
    f = transf(sis, 'Base T', [0 0 -0.005], '', 0, [220 40]);
    lp(sis, W, entrada(f));
    lp(sis, saida(f), solido(sis, 'Base', 'cil', [1.15*par.rb 0.01], cinza, [320 40]));

    % --- disco: Px Py Pz Rz Ry Rx ---
    x = 400; y = 120;
    F = W;
    eixos = {'x', 'y', 'z'};
    rotIda  = {{'+Y', 90}, {'+X', -90}, {'', 0}};     % leva o eixo z da junta ao eixo x / y / z
    for k = 1:3
        [F, x] = junta_eixo(sis, F, sprintf('Disco P%s', eixos{k}), 'prism', rotIda{k}, ...
            sprintf('Separa q/%d', k), 'm', x, y);
    end
    rotRot = {{'', 0}, {'+X', -90}, {'+Y', 90}};      % Rz(psi), Ry(theta), Rx(phi)
    sinal  = [6 5 4];
    nomesR = {'Rz psi', 'Ry theta', 'Rx phi'};
    for k = 1:3
        [F, x] = junta_eixo(sis, F, ['Disco ' nomesR{k}], 'rev', rotRot{k}, ...
            sprintf('Separa q/%d', sinal(k)), 'rad', x, y);
    end
    lp(sis, F, solido(sis, 'Disco', 'cil', [1.15*par.rp 0.02], azul, [x y]));
    ft = transf(sis, 'Ferramenta T', [0 0 par.e(3)/2], '', 0, [x y+80]);
    lp(sis, F, entrada(ft));
    lp(sis, saida(ft), solido(sis, 'Ferramenta', 'cil', [0.008 par.e(3)], escuro, [x+80 y+80]));
    ftcp = transf(sis, 'TCP T', [0 0 par.e(3)], '', 0, [x y+160]);
    lp(sis, F, entrada(ftcp));
    lp(sis, saida(ftcp), solido(sis, 'TCP', 'esf', 0.014, vermelho, [x+80 y+160]));
    % referencial da ferramenta no TCP: x_f = tangente (vermelho),
    % y_f = z_f x x_f (verde), z_f = normal (azul). A orientacao do disco
    % e R = [x_f y_f z_f], entao os eixos do TCP sao exatamente esses.
    % referencial fixo {0} no centro da base
    try
        triade(sis, saida(ftcp), 'Ref ferramenta', 0.08, [x+200 y+160]);
        triade(sis, W, 'Ref base {0}', 0.12, [220 360]);
        fprintf('Referencial da ferramenta (x tangente, y = z x x, z normal) desenhado no TCP.\n');
    catch ME
        fprintf(2, 'Referenciais nao desenhados (%s). A plataforma continua.\n', ME.message);
    end

    % --- 6 pernas ---
    for i = 1:6
        y = 420 + 140*(i-1); x = 400;
        fb = transf(sis, sprintf('B%d', i), par.B(:,i).', '+Z', rad2deg(par.vis.alfa0(i)), [x y]);
        lp(sis, W, entrada(fb));
        lp(sis, saida(fb), solido(sis, sprintf('Junta U%d', i), 'esf', 0.018, [0.9 0.9 0.9], [x y+70]));
        x = x + 90;
        [Fz, x] = junta_eixo(sis, saida(fb), sprintf('Perna%d giro z', i), 'rev', {'', 0}, ...
            sprintf('Separa a/%d', i), 'rad', x, y);
        [Fy, x] = junta_eixo(sis, Fz, sprintf('Perna%d giro y', i), 'rev', {'+X', -90}, ...
            sprintf('Separa b/%d', i), 'rad', x, y);
        % cilindro (fixo na base da perna), centrado em c/2 ao longo da perna
        fc = transf(sis, sprintf('Cil%d T', i), [0 0 par.vis.c/2], '', 0, [x y+70]);
        lp(sis, Fy, entrada(fc));
        lp(sis, saida(fc), solido(sis, sprintf('Cilindro%d', i), 'cil', [0.022 par.vis.c], escuro, [x+80 y+70]));
        % junta prismatica: o seguidor fica na junta esferica A_i
        [Fp, x] = junta_eixo(sis, Fy, sprintf('Perna%d L', i), 'prism', {'', 0}, ...
            sprintf('Separa L/%d', i), 'm', x, y);
        fh = transf(sis, sprintf('Haste%d T', i), [0 0 -par.vis.r/2], '', 0, [x y+70]);
        lp(sis, Fp, entrada(fh));
        lp(sis, saida(fh), solido(sis, sprintf('Haste%d', i), 'cil', [0.012 par.vis.r], laranja, [x+80 y+70]));
        lp(sis, Fp, solido(sis, sprintf('Junta S%d', i), 'esf', 0.016, amarelo, [x y]));
    end

    % --- tarefa: superficie (translucida) e trajetoria desejada (fita escura) ---
    % arquivos STL gerados para par.traj; o InitFcn do modelo
    % (stewart_init_modelo) gera de novo para a superficie escolhida.
    try
        [arqS, arqT] = stewart_vis_stl(par);
        lp(sis, W, solido_arquivo(sis, 'Superficie (tarefa)', arqS, [0.30 0.80 0.45], 0.45, [220 220]));
        lp(sis, W, solido_arquivo(sis, 'Trajetoria desejada', arqT, [0.10 0.10 0.12], 1.0, [220 300]));
    catch ME
        fprintf(2, 'Superficie/trajetoria nao adicionadas ao 3D (%s). A plataforma continua.\n', ME.message);
        try, delete_block([sis '/Superficie (tarefa)']); catch, end
        try, delete_block([sis '/Trajetoria desejada']); catch, end
    end
    try, set_param(mdl, 'SimMechanicsOpenEditorOnUpdate', 'on'); catch, end
    ok = true;
    fprintf('Plataforma 3D em Simscape Multibody criada (Mechanics Explorer abre ao simular).\n');
catch ME
    fprintf(2, 'Nao foi possivel montar a plataforma 3D em Simscape: %s\n', ME.message);
    for k = 1:numel(ME.stack), fprintf(2, '   em %s (linha %d)\n', ME.stack(k).name, ME.stack(k).line); end
    try, delete_block(sis); catch, end
end
end

%% ------------------------------------------------------------------------
function [F, x] = junta_eixo(sis, Fant, nome, tipo, rot, sinal, unidade, x, y)
% (giro fixo para levar z ao eixo desejado) -> junta com movimento imposto
% pelo sinal -> (giro de volta). Devolve o referencial seguidor F.
F = Fant;
if ~isempty(rot{1})
    t1 = transf(sis, [nome ' ida'], [0 0 0], rot{1}, rot{2}, [x y]);
    lp(sis, F, entrada(t1)); F = saida(t1); x = x + 70;
end
blk = [sis '/' nome];
% O nome do parametro muda com a versao do Simscape (MotionActuationMode,
% PzMotionActuationMode, RzMotionActuationMode...): testa todos.
if strcmp(tipo, 'prism')
    add_block('sm_lib/Joints/Prismatic Joint', blk, 'Position', [x y x+40 y+40]);
    eixo = 'Pz';
else
    add_block('sm_lib/Joints/Revolute Joint', blk, 'Position', [x y x+40 y+40]);
    eixo = 'Rz';
end
setp(blk, {'MotionActuationMode', [eixo 'MotionActuationMode']}, 'InputMotion');
for v = {'ComputedTorque', 'ComputedForce', 'Computed'}
    if setp(blk, {'TorqueActuationMode', 'ForceActuationMode', [eixo 'TorqueActuationMode'], ...
            [eixo 'ForceActuationMode']}, v{1}, true)
        break;
    end
end
ph = get_param(blk, 'PortHandles');
if numel(ph.LConn) + numel(ph.RConn) < 3
    error('stewart:simscape', 'Junta "%s" nao ficou com entrada de movimento (q).', blk);
end
lp(sis, F, ph.LConn(1));                     % B (base)
Fj = ph.RConn(1);                            % F (seguidor)
outras = [ph.LConn(2:end), ph.RConn(2:end)]; % porta do sinal de movimento q
% conversor Simulink -> sinal fisico (com filtro: fornece q, q' e q'')
cv = [sis '/PS ' nome];
add_block('nesl_utility/Simulink-PS Converter', cv, 'Position', [x-5 y+55 x+25 y+75]);
setp(cv, 'Unit', unidade);
setp(cv, 'FilteringAndDerivatives', 'filter');
setp(cv, 'SimscapeFilterOrder', '2');
setp(cv, 'InputFilterTimeConstant', '0.002');
add_line(sis, sinal, ['PS ' nome '/1'], 'autorouting', 'on');
phc = get_param(cv, 'PortHandles');
lp(sis, phc.RConn(1), outras(1));
F = Fj; x = x + 70;
if ~isempty(rot{1})
    t2 = transf(sis, [nome ' volta'], [0 0 0], rot{1}, -rot{2}, [x y]);
    lp(sis, F, entrada(t2)); F = saida(t2); x = x + 70;
end
end

function blk = transf(sis, nome, trans, eixo, ang, xy)
% Rigid Transform: giro em torno de um eixo padrao + translacao cartesiana
blk = [sis '/' nome];
add_block('sm_lib/Frames and Transforms/Rigid Transform', blk, 'Position', [xy xy+40]);
% (mesmos parametros do modelo do Meca500: eixo arbitrario, angulo em graus)
eixos = struct('X', [1 0 0], 'Y', [0 1 0], 'Z', [0 0 1]);
if ~isempty(eixo) && ang ~= 0
    v = eixos.(eixo(2)); if eixo(1) == '-', v = -v; end
    setp(blk, 'RotationMethod', 'ArbitraryAxis');
    setp(blk, 'RotationArbitraryAxis', mat2str(v));
    setp(blk, 'RotationAngle', num2str(ang, 12));
    setp(blk, 'RotationAngleUnits', 'deg', true);
else
    setp(blk, 'RotationMethod', 'None', true);
end
if any(trans ~= 0)
    setp(blk, 'TranslationMethod', 'Cartesian');
    setp(blk, 'TranslationCartesianOffset', mat2str(trans, 12));
    setp(blk, 'TranslationCartesianOffsetUnits', 'm', true);
end
end

function p = solido(sis, nome, forma, dims, cor, xy)
blk = [sis '/' nome];
switch forma
    case 'cil'
        add_block('sm_lib/Body Elements/Cylindrical Solid', blk, 'Position', [xy xy+40]);
        setp(blk, 'CylinderRadius', num2str(dims(1), 12));
        setp(blk, 'CylinderRadiusUnits', 'm', true);
        setp(blk, 'CylinderLength', num2str(dims(2), 12));
        setp(blk, 'CylinderLengthUnits', 'm', true);
    case 'esf'
        add_block('sm_lib/Body Elements/Spherical Solid', blk, 'Position', [xy xy+40]);
        setp(blk, 'SphereRadius', num2str(dims(1), 12));
        setp(blk, 'SphereRadiusUnits', 'm', true);
end
cores_simples(blk, cor, 1);
p = porta1(blk);
end

function triade(sis, Fbase, nome, comp, xy)
% tres setas (haste + ponta) nos eixos x (vermelho), y (verde), z (azul)
cores = {[0.9 0.1 0.1], [0.1 0.7 0.1], [0.1 0.3 0.95]};
eixo  = {'x', 'y', 'z'};
rot   = {{'+Y', 90}, {'+X', -90}, {'', 0}};      % leva o eixo z do cilindro ao eixo x / y / z
dir   = eye(3);
r = max(0.0025, comp/30);
for k = 1:3
    nk = sprintf('%s %s', nome, eixo{k});
    xyk = xy + [0 60*(k-1)];
    fh = transf(sis, [nk ' haste T'], comp/2*dir(k,:), rot{k}{1}, rot{k}{2}, xyk);
    lp(sis, Fbase, entrada(fh));
    lp(sis, saida(fh), solido(sis, [nk ' haste'], 'cil', [r comp], cores{k}, xyk + [80 0]));
    fp = transf(sis, [nk ' ponta T'], comp*dir(k,:), '', 0, xyk + [160 0]);
    lp(sis, Fbase, entrada(fp));
    lp(sis, saida(fp), solido(sis, [nk ' ponta'], 'esf', 2.2*r, cores{k}, xyk + [240 0]));
end
end

function p = solido_arquivo(sis, nome, arq, cor, opac, xy)
% solido lido de arquivo STL (File Solid, R2019b+; antes: Solid "From File")
blk = [sis '/' nome];
try
    add_block('sm_lib/Body Elements/File Solid', blk, 'Position', [xy xy+40]);
catch
    add_block('sm_lib/Body Elements/Solid', blk, 'Position', [xy xy+40]);
    setp(blk, 'GeometryShape', 'FromFile');
end
setp(blk, 'ExtGeomFileName', arq);
setp(blk, 'UnitType', 'Custom', true);
setp(blk, 'ExtGeomFileUnits', 'm', true);
setp(blk, 'InertiaType', 'PointMass', true);     % so visual: preso ao mundo
setp(blk, 'Mass', '1e-6', true);
cores_simples(blk, cor, opac);
p = porta1(blk);
end

function cores_simples(blk, cor, opac)
% cor e transparencia (nomes do modelo do Meca500; os antigos como reserva)
setp(blk, 'GraphicType', 'FromGeometry', true);
setp(blk, 'GraphicVisPropType', 'SimpleVisualProperties', true);
setp(blk, 'GraphicDiffuseColor', mat2str(cor), true);
setp(blk, 'GraphicOpacity', num2str(opac), true);
end

function p = porta1(blk)
ph = get_param(blk, 'PortHandles');
p = [ph.LConn ph.RConn];
p = p(1);
end

function p = entrada(blk), ph = get_param(blk, 'PortHandles'); p = ph.LConn(1); end
function p = saida(blk),   ph = get_param(blk, 'PortHandles'); p = ph.RConn(1); end

function lp(sis, a, b)
add_line(sis, a, b, 'autorouting', 'on');
end

function ok = setp(blk, nome, valor, opcional)
% define um parametro do bloco. "nome" pode ser uma lista de nomes
% alternativos (o nome muda entre versoes do Simscape): usa o primeiro que
% funcionar. Se nenhum existir, procura parametros cujo nome TERMINA com
% ele. Se nada servir e nao for opcional, o erro lista os parametros do bloco.
if nargin < 4, opcional = false; end
if ischar(nome), nome = {nome}; end
ok = false; msg = '';
for k = 1:numel(nome)
    try
        set_param(blk, nome{k}, valor); ok = true; return;
    catch ME
        msg = ME.message;
    end
end
nomes = {};
try, nomes = fieldnames(get_param(blk, 'DialogParameters')); catch, end
for k = 1:numel(nome)
    n0 = nome{k};
    alvo = nomes(cellfun(@(n) numel(n) > numel(n0) && strcmpi(n(end-numel(n0)+1:end), n0), nomes));
    for j = 1:numel(alvo)
        try, set_param(blk, alvo{j}, valor); ok = true; catch, end
    end
    if ok, return; end
end
if ~opcional
    error('stewart:simscape', 'Bloco "%s": parametro %s = %s falhou (%s)\n   Parametros deste bloco: %s', ...
        blk, strjoin(nome, ' / '), valor, msg, strjoin(nomes.', ', '));
end
end
