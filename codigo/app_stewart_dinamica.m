function fig = app_stewart_dinamica()
% APP_STEWART_DINAMICA  Interface da plataforma de Stewart (dinamica + controle no Simulink).
% Rode na pasta "codigo":   >> app_stewart_dinamica
%
% Tudo por botoes, na ordem da apresentacao:
%   1) escolher a movimentacao (plano inclinado, elipsoide, superficie qualquer)
%   2) ajustar o controlador (ts, criterio 2%/5%, zeta) -> ganhos automaticos
%   3) Espaco de trabalho -> Abrir Simulink -> SIMULAR (a plataforma se move
%      no Mechanics Explorer, DENTRO do Simulink) -> Graficos / Scopes
% A plataforma 3D so existe no modelo Simulink (Simscape Multibody); o app
% nao desenha a plataforma.
% A tela principal tem SO os botoes; graficos, espaco de trabalho e ajuda
% abrem em janelas proprias. As contas rodam dentro dos blocos do Simulink
% (pasta blocos/); o app so prepara os parametros e chama o modelo stewart_EL.

pasta = fileparts(mfilename('fullpath'));
addpath(pasta); addpath(fullfile(pasta, 'blocos'));
if verLessThan('matlab', '9.5')
    error('Este app precisa do MATLAB R2018b ou mais novo (uifigure/uigridlayout).');
end

tem_simulink = false;
try
    tem_simulink = ~isempty(ver('simulink')) && license('test', 'Simulink');
catch
end

% ----------------------------- estado -----------------------------
par = parametros_stewart();
res = []; tr = []; ocupado = false;
superficies  = {'plano', 'elipsoide', 'livre'};
rot_superf   = {'Plano inclinado (12 graus)', 'Elipsoide', 'Superficie qualquer'};
scopes = {'Pernas L (ref x obtido)', 'Velocidade pernas (ref x obtido)', 'Aceleracao pernas (ref x obtido)', ...
          'Erro das pernas', 'Pose (ref x cin. direta)', ...
          'Forcas (controlador x calculada)', 'Lambda', 'Registro e Analise/Phi (deve ficar ~0)'};

% ------------- janela ajustada a tela de QUALQUER computador -------------
% Tela principal SO COM BOTOES (painel de atalhos). Graficos, espaco de
% trabalho e ajuda abrem em janelas proprias; a plataforma 3D aparece no
% Simulink (Mechanics Explorer). Le a resolucao do monitor principal:
% largura fixa pequena, altura ate 90% da tela, rolagem se nao couber.
T = stewart_tela(); tela = T.pos;
w = min(440, 0.92*tela(3)); h = min(760, 0.90*tela(4));
fig = uifigure('Name', 'Stewart 6-UPS - painel', ...
    'Position', [tela(1) + (tela(3) - w)/2, tela(2) + (tela(4) - h)/2, w, h], ...
    'Color', [.12 .12 .12]);
try, fig.AutoResizeChildren = 'off'; catch, end
escuro = [.12 .12 .12]; painel = [.16 .17 .20]; texto = [.92 .92 .92];

esq = uigridlayout(fig, [5 1]);
esq.RowHeight = {28, 92, 150, 350, '1x'}; esq.Padding = [8 8 8 8]; esq.RowSpacing = 6;
esq.BackgroundColor = escuro;
try, esq.Scrollable = 'on'; catch, end

lbTitulo = uilabel(esq, 'Text', 'PLATAFORMA DE STEWART 6-UPS', 'FontWeight', 'bold', ...
    'FontSize', 15, 'FontColor', texto, 'HorizontalAlignment', 'center');

% ---- 1. movimentacao
p1 = uipanel(esq, 'Title', '1. Movimentacao do manipulador', 'ForegroundColor', texto, 'BackgroundColor', painel);
g1 = uigridlayout(p1, [2 1]); g1.RowHeight = {26, '1x'}; g1.BackgroundColor = painel; g1.Padding = [6 4 6 4];
ddSup = uidropdown(g1, 'Items', rot_superf, 'ItemsData', superficies, 'Value', 'plano', ...
    'ValueChangedFcn', @(~,~) trocouSuperficie());
lbSup = uilabel(g1, 'Text', '', 'FontColor', texto, 'FontSize', 11);
try, lbSup.WordWrap = 'on'; catch, end

% ---- 2. controlador
p2 = uipanel(esq, 'Title', '2. Controlador (ganhos automaticos)', 'ForegroundColor', texto, 'BackgroundColor', painel);
g2 = uigridlayout(p2, [4 2]); g2.RowHeight = {24, 24, 24, '1x'}; g2.ColumnWidth = {'1x', '1x'};
g2.BackgroundColor = painel; g2.Padding = [6 4 6 4]; g2.RowSpacing = 3;
uilabel(g2, 'Text', 'Tempo de assentamento [s]', 'FontColor', texto);
edTs = uieditfield(g2, 'numeric', 'Value', 0.25, 'Limits', [0.02 5], 'ValueChangedFcn', @(~,~) atualizarPar());
uilabel(g2, 'Text', 'Criterio', 'FontColor', texto);
ddCrit = uidropdown(g2, 'Items', {'2 %', '5 %'}, 'ItemsData', [0.02 0.05], 'Value', 0.02, ...
    'ValueChangedFcn', @(~,~) atualizarPar());
uilabel(g2, 'Text', 'Amortecimento zeta', 'FontColor', texto);
edZeta = uieditfield(g2, 'numeric', 'Value', 1, 'Limits', [0.1 3], 'ValueChangedFcn', @(~,~) atualizarPar());
lbGanhos = uilabel(g2, 'Text', '', 'FontColor', [.6 .85 1], 'FontSize', 11);
lbGanhos.Layout.Row = 4; lbGanhos.Layout.Column = [1 2];

% ---- 3. passo a passo
p3 = uipanel(esq, 'Title', '3. Passo a passo', 'ForegroundColor', texto, 'BackgroundColor', painel);
g3 = uigridlayout(p3, [10 2]); g3.RowHeight = repmat({27}, 1, 10); g3.ColumnWidth = {'1x', '1x'};
g3.BackgroundColor = painel; g3.Padding = [6 4 6 4]; g3.RowSpacing = 4;
bWs  = botao(g3, 1, [1 2], 'a) Espaco de trabalho (antes da trajetoria)', @espacoTrabalho, [.08 .38 .43]);
bSl  = botao(g3, 2, [1 2], 'b) Abrir o modelo no Simulink', @abrirSimulink, []);
bSim = botao(g3, 3, [1 2], 'c) SIMULAR (plataforma se move no Simulink)', @simular, [.08 .42 .72]);
bSim.FontWeight = 'bold';
bAn  = botao(g3, 4, [1 2], 'd) Ver o movimento de novo (roda o Simulink)', @animar, []);
bGr  = botao(g3, 5, [1 2], 'e) Graficos do relatorio', @graficosRelatorio, []);
ddScope = uidropdown(g3, 'Items', scopes, 'Value', scopes{1});
ddScope.Layout.Row = 6; ddScope.Layout.Column = [1 2];
bSc  = botao(g3, 7, 1, 'f) Abrir scope', @abrirScope, []);
bTodos = botao(g3, 7, 2, 'Abrir todos os scopes', @abrirTodosScopes, []);
cbSim = uicheckbox(g3, 'Text', 'Usar Simulink', 'Value', tem_simulink, 'FontColor', texto, 'Enable', onoff(tem_simulink));
cbSim.Layout.Row = 8; cbSim.Layout.Column = 1;
bTeste = botao(g3, 8, 2, 'Rodar testes', @rodarTestes, []);
bRec = botao(g3, 9, [1 2], 'Recriar modelo Simulink a partir do codigo', @recriarModelo, [.45 .35 .10]);
bAj  = botao(g3, 10, [1 2], 'Ajuda: o que falar em cada passo', @irAjuda, []);
botoes = [bWs bSl bSim bAn bGr bSc bTodos bTeste bRec];

% ---- status (mensagens curtas)
txtStatus = uitextarea(esq, 'Editable', 'off', 'FontSize', 11, 'Value', {''}, ...
    'BackgroundColor', [.08 .08 .09], 'FontColor', [.85 .95 .85]);

ajustarLayout();
try, fig.SizeChangedFcn = @(~,~) ajustarLayout(); catch, end
atualizarPar(); trocouSuperficie();
status('Pronto. Siga os botoes a) -> f). Graficos abrem em janelas proprias; a plataforma 3D aparece no Simulink.');
if ~tem_simulink
    status('Simulink nao encontrado: a simulacao usa as mesmas funcoes dos blocos fora do Simulink.');
end

% =========================== CALLBACKS ===========================
    function atualizarPar()
        par = parametros_stewart('ts', edTs.Value, 'criterio', ddCrit.Value, 'zeta', edZeta.Value);
        lbGanhos.Text = sprintf('wn = %.2f rad/s   Kp = %.1f   Kd = %.2f', par.ctrl.wn, par.ctrl.Kp, par.ctrl.Kd);
    end

    function trocouSuperficie()
        tp = stewart_param_trajetoria(ddSup.Value, par);
        desc = {'Plano inclinado 12 graus; ferramenta normal ao plano.', ...
                'Calota de elipsoide; a normal muda ao longo do caminho.', ...
                'Superficie ondulada z = f(x,y) qualquer.'};
        lbSup.Text = sprintf('%s Duracao %.1f s.', desc{tp.tipo}, tp.Ttotal);
        try, lbSup.Tooltip = sprintf('%s Duracao %.1f s (polinomio de 5a ordem).', desc{tp.tipo}, tp.Ttotal); catch, end
        res = []; tr = [];
    end

    function espacoTrabalho(~, ~)
        status('Calculando o espaco de trabalho (grade 31x31x31)...');
        trW = stewart_trajetoria(ddSup.Value, par, struct('dt', 0.01));
        fW = stewart_figura(['Espaco de trabalho - ' ddSup.Value], 1000, 720);
        ws = stewart_workspace(par, [0;0;0], axes('Parent', fW), trW);
        status(sprintf('Workspace: %d pontos alcancaveis, volume %.4f m^3. Trajetoria (vermelho) dentro dele: %s.', ...
            size(ws.pontos, 2), ws.volume, simnao(trW.dentro_dos_cursos)));
    end

    function abrirSimulink(~, ~)
        if ~cbSim.Value, status('Marque "Usar Simulink" (precisa do Simulink instalado).'); return; end
        status('Preparando o modelo stewart_EL...');
        tp = stewart_trajetoria(ddSup.Value, par, struct('dt', 0.01));
        p = par; p.traj = tp.par_traj;
        X0 = tp.X(:,1) + [0;0;-0.004;0;0;0];
        assignin('base', 'par', p);
        assignin('base', 'q0', [X0; bl_ci(X0, zeros(6,1), zeros(6,1), p)]);
        assignin('base', 'qd0', zeros(12,1));
        aviso = stewart_preparar_modelo(false);
        open_system('stewart_EL');
        if ~isempty(aviso), status(aviso); end
        status('Modelo stewart_EL.slx aberto: Planejamento -> Cin. Inversa -> Controlador -> Dinamica EL -> Integradores.');
    end

    function recriarModelo(~, ~)
        if ~cbSim.Value, status('Precisa do Simulink para recriar o modelo.'); return; end
        sel = uiconfirm(fig, ['Isto apaga stewart_EL.slx e monta o modelo de novo a partir do codigo de blocos/. ' ...
            'Mudancas feitas a mao no .slx serao perdidas. Continuar?'], 'Recriar modelo', ...
            'Options', {'Recriar', 'Cancelar'}, 'DefaultOption', 2, 'CancelOption', 2);
        if ~strcmp(sel, 'Recriar'), return; end
        status(stewart_preparar_modelo(true));
        open_system('stewart_EL');
    end

    function simular(~, ~)
        atualizarPar();
        modo = 'Simulink'; if ~cbSim.Value, modo = 'sem Simulink'; end
        status(sprintf('Simulando "%s" (%s)... a plataforma se move no Mechanics Explorer (Simscape).', ddSup.Value, modo));
        [res, tr] = stewart_executar(ddSup.Value, par, cbSim.Value);
        p = par; p.traj = tr.par_traj;
        assignin('base', 'res', res); assignin('base', 'tr', tr); assignin('base', 'par', p);
        e = res.Lref - res.L;
        status(sprintf(['Simulacao concluida. Erro final max = %.2e m; |Phi| max = %.1e; ' ...
            'diferenca F controlador x calculada (fim) = %.1e N.'], ...
            max(abs(e(:,end))), max(abs(res.Phi(:))), max(abs(res.F(:,end) - res.Fcalc(:,end)))));
        nomes = fieldnames(res.termos); txt = 'Pico dos termos [N]:';
        for j = 1:numel(nomes)
            txt = sprintf('%s %s %.3g;', txt, nomes{j}, max(abs(res.termos.(nomes{j})(:))));
        end
        status(txt);
        status('Variaveis res, tr e par foram para o Workspace do MATLAB. Botao e) abre os graficos.');
    end

    function animar(~, ~)
        % o movimento e mostrado PELO SIMULINK (plataforma 3D em Simscape Multibody no modelo)
        if ~cbSim.Value
            status('O movimento da plataforma so e mostrado no Simulink (Simscape). Marque "Usar Simulink".'); return;
        end
        p = par; p.traj = stewart_param_trajetoria(ddSup.Value, par);
        X0 = bloco_planejamento(0, p) + [0;0;-0.004;0;0;0];
        assignin('base', 'par', p);
        assignin('base', 'q0', [X0; bl_ci(X0, zeros(6,1), zeros(6,1), p)]);
        assignin('base', 'qd0', zeros(12,1));
        stewart_preparar_modelo(false);
        status('Rodando o Simulink: o Mechanics Explorer mostra a plataforma 3D se movendo (use o botao de replay dele para rever).');
        sim('stewart_EL', 'StopTime', num2str(p.traj.Ttotal));
    end

    function irAjuda(~, ~)
        Ta = stewart_tela(); ta = Ta.pos;
        wa = min(820, 0.8*ta(3)); ha = min(640, 0.8*ta(4));
        fa = uifigure('Name', 'Ajuda - o que falar em cada passo', ...
            'Position', [ta(1) + (ta(3) - wa)/2, ta(2) + (ta(4) - ha)/2, wa, ha]);
        ga = uigridlayout(fa, [1 1]);
        uitextarea(ga, 'Editable', 'off', 'FontSize', max(10, round(13*Ta.esc)), 'Value', textoAjuda());
    end

    function graficosRelatorio(~, ~)
        if isempty(res), status('Clique em SIMULAR primeiro.'); return; end
        stewart_graficos(res, tr, par, tr.superficie.nome);
        status('Janela "Resultados" aberta (uma aba por grafico, cada perna separada).');
    end

    function abrirScope(~, ~)
        if ~cbSim.Value || ~bdIsLoaded('stewart_EL')
            status('Abra o modelo (botao b) e simule (botao c) antes de abrir os scopes.'); return;
        end
        open_system(['stewart_EL/' ddScope.Value]);
    end

    function abrirTodosScopes(~, ~)
        if ~cbSim.Value || ~bdIsLoaded('stewart_EL')
            status('Abra o modelo (botao b) e simule (botao c) antes de abrir os scopes.'); return;
        end
        for k = 1:numel(scopes), open_system(['stewart_EL/' scopes{k}]); end
    end

    function rodarTestes(~, ~)
        status('Rodando testes numericos...');
        addpath(fullfile(pasta, 'testes'));
        saida = evalc('testar_stewart');
        linhas = strsplit(strtrim(saida), newline);
        txtStatus.Value = [linhas(:); {''}; txtStatus.Value(:)];
    end

% =========================== AUXILIARES ===========================
    function ajustarLayout()
        % alturas e fontes proporcionais ao tamanho ATUAL da janela
        if ~isvalid(fig), return; end
        pf = fig.Position; W = pf(3); H = pf(4);
        u = floor((H - 230)/20);                % 20 "linhas" na coluna
        u = min(28, max(19, u));
        fs = 10 + (u >= 23) + (u >= 27);        % 10, 11 ou 12 pt
        esq.RowHeight = {u+2, 4*u+30, 4*u+40, 10*u+56, '1x'};   % 1 linha de lista + 3 de texto
        g1.RowHeight = {u, '1x'};
        g2.RowHeight = {u, u, u, '1x'}; g2.RowSpacing = 3;
        g3.RowHeight = repmat({u}, 1, 10); g3.RowSpacing = 3;
        tipos = {'uibutton', 'uilabel', 'uidropdown', 'uicheckbox', 'uinumericeditfield'};
        for it = 1:numel(tipos)
            try
                cs = findall(fig, 'Type', tipos{it});
                for ic = 1:numel(cs), cs(ic).FontSize = fs; end
            catch
            end
        end
        lbTitulo.FontSize = fs + 3;
        txtStatus.FontSize = fs;
    end


    function b = botao(g, lin, col, txt, fn, cor)
        b = uibutton(g, 'Text', txt, 'ButtonPushedFcn', @(s,e) executar(fn, s, e));
        b.Layout.Row = lin; b.Layout.Column = col;
        if ~isempty(cor), b.BackgroundColor = cor; b.FontColor = [1 1 1]; end
    end

    function executar(fn, s, e)
        if ocupado, return; end
        ocupado = true; set(botoes, 'Enable', 'off'); drawnow;
        try
            fn(s, e);
        catch ME
            status(['ERRO: ' ME.message]);
            uialert(fig, ME.message, 'Erro');
        end
        ocupado = false;
        if isvalid(fig), set(botoes, 'Enable', 'on'); end
    end

    function status(msg)
        if ~isvalid(fig), return; end
        txtStatus.Value = [{sprintf('[%s] %s', datestr(now, 'HH:MM:SS'), msg)}; txtStatus.Value(:)];
        drawnow limitrate;
    end
end

% ---------------- funcoes locais (fora do app) ----------------
function s = onoff(v)
if v, s = 'on'; else, s = 'off'; end
end

function s = simnao(v)
if v, s = 'sim'; else, s = 'NAO'; end
end

function c = textoAjuda()
c = {
'ROTEIRO DA APRESENTACAO (um botao por passo)'
''
'Stewart 6-UPS: base fixa, disco movel, 6 pernas prismaticas.'
'Junta universal na base, esferica no disco. Ancoragens em pares (pernas alinhadas).'
''
'a) Espaco de trabalho: calculado ANTES da trajetoria. Um ponto vale se todas as pernas'
'   ficam dentro do curso [0.28, 0.72] m e o Jacobiano nao e singular (cond(J) < 200).'
''
'b) Simulink (diagrama do quadro): Clock -> Planejamento -> Cinematica Inversa ->'
'   Controlador -> Dinamica Euler-Lagrange -> Integrador (q_dd -> q_d) -> Integrador (q_d -> q).'
'   Linha de baixo: Cinematica Direta (L -> pose) e Dinamica Inversa (forca calculada).'
'   TODAS as contas estao dentro dos blocos MATLAB Function; do MATLAB vem so "par", q0 e qd0.'
''
'   Coordenadas: q = [x y z phi theta psi L1..L6] (12).'
'   Restricoes: 6 (uma por perna)  Phi_i = 1/2 (s_i''s_i - L_i^2) = 0,  s_i = p + R P_i - B_i.'
'   GDL = 12 - 6 = 6.'
'   Dinamica: [M Jphi''; Jphi 0][q_dd; lambda] = [tau - H1 - H2 - D - G; -Jphi_d q_d]'
'   H1 = centrifugo, H2 = Coriolis, D = atrito viscoso, G = gravidade, tau = [0; F].'
''
'c) SIMULAR: roda o modelo; o controlador (torque calculado) segue a trajetoria.'
'   Ganhos automaticos: wn tal que o 2a ordem assente em ts (criterio 2% ou 5%),'
'   Kp = wn^2, Kd = 2 zeta wn.'
''
'd) Movimento: feito SO PELO SIMULINK. A plataforma e montada em Simscape Multibody dentro do modelo'
'   (subsistema "Plataforma 3D (Simscape)") e o Mechanics Explorer mostra ela se movendo,'
'   com as juntas movidas pelo q que sai dos integradores (so visual; a dinamica e a de Euler-Lagrange).'
'   No Mechanics Explorer aparecem tambem a superficie escolhida (plano / elipsoide / qualquer)'
'   e a trajetoria desejada (fita escura); a ponta vermelha da ferramenta percorre a fita.'
''
'e) Graficos: desejado x obtido (posicao, velocidade, aceleracao), erro,'
'   forca do controlador x forca calculada, termos (inercial, centrifugo, Coriolis,'
'   atrito, gravitacional), lambda e Phi.'
''
'f) Scopes do Simulink: os mesmos sinais vistos dentro do proprio modelo.'
};
end
