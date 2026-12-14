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
