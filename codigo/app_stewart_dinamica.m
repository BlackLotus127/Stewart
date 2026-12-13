function fig = app_stewart_dinamica()
% APP_STEWART_DINAMICA  Interface da plataforma de Stewart (dinamica + controle no Simulink).
% Rode na pasta "codigo":   >> app_stewart_dinamica
%
% Tudo por botoes, na ordem da apresentacao:
%   1) escolher a movimentacao (plano inclinado, elipsoide, superficie qualquer)
%   2) ajustar o controlador (ts, criterio 2%/5%, zeta) -> ganhos automaticos
%   3) Desenho -> Espaco de trabalho -> Abrir Simulink -> SIMULAR -> Animacao
%      -> Graficos do relatorio / Scopes do Simulink
% As contas rodam dentro dos blocos do Simulink (pasta blocos/); o app so
% prepara os parametros, chama o modelo stewart_EL e mostra os resultados.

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
res = []; tr = []; parar = false; ocupado = false;
superficies  = {'plano', 'elipsoide', 'livre'};
rot_superf   = {'Plano inclinado (12 graus)', 'Elipsoide', 'Superficie qualquer'};
scopes = {'Pernas L (ref x obtido)', 'Velocidade pernas (ref x obtido)', 'Aceleracao pernas (ref x obtido)', ...
          'Erro das pernas', 'Pose (ref x cin. direta)', ...
          'Forcas (controlador x calculada)', 'Lambda', 'Registro e Analise/Phi (deve ficar ~0)'};

% ------------- janela ajustada a tela de QUALQUER computador -------------
% Le a resolucao do monitor principal (Windows, Mac, Linux, MATLAB Online,
% notebook, monitor grande, escala de DPI) e:
%  - abre a janela com no maximo 94% x 88% da tela, centralizada;
%  - recalcula alturas das linhas e fontes sempre que a janela muda de
%    tamanho (ajustarLayout), para nada ficar cortado em telas pequenas;
%  - liga a barra de rolagem da coluna de botoes quando mesmo assim nao couber.
T = stewart_tela(); tela = T.pos;
w = min(1300, 0.94*tela(3)); h = min(820, 0.88*tela(4));
fig = uifigure('Name', 'Plataforma de Stewart 6-UPS - Dinamica e Controle (Simulink)', ...
    'Position', [tela(1) + (tela(3) - w)/2, tela(2) + (tela(4) - h)/2, w, h], ...
    'Color', [.12 .12 .12]);
try, fig.AutoResizeChildren = 'off'; catch, end
escuro = [.12 .12 .12]; painel = [.16 .17 .20]; texto = [.92 .92 .92];

root = uigridlayout(fig, [1 2]);
root.ColumnWidth = {300, '1x'}; root.Padding = [6 6 6 6]; root.BackgroundColor = escuro;

% =========================== LADO ESQUERDO ===========================
esq = uigridlayout(root, [5 1]);
esq.RowHeight = {28, 92, 150, 382, '1x'}; esq.Padding = [0 0 0 0]; esq.RowSpacing = 6;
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
g2 = uigridlayout(p2, [4 2]); g2.RowHeight = {24, 24, 24, '1x'}; g2.ColumnWidth = {150, '1x'};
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
g3 = uigridlayout(p3, [11 2]); g3.RowHeight = repmat({27}, 1, 11); g3.ColumnWidth = {'1x', '1x'};
g3.BackgroundColor = painel; g3.Padding = [6 4 6 4]; g3.RowSpacing = 4;
bDes = botao(g3, 1, [1 2], 'a) Desenho da plataforma', @desenhar, []);
bWs  = botao(g3, 2, [1 2], 'b) Espaco de trabalho (antes da trajetoria)', @espacoTrabalho, [.08 .38 .43]);
bSl  = botao(g3, 3, [1 2], 'c) Abrir o modelo no Simulink', @abrirSimulink, []);
bSim = botao(g3, 4, [1 2], 'd) SIMULAR', @simular, [.08 .42 .72]);
bSim.FontWeight = 'bold';
bAn  = botao(g3, 5, 1, 'e) Animacao 3D', @animar, []);
bPa  = uibutton(g3, 'Text', 'PARAR', 'BackgroundColor', [.52 .16 .16], 'FontColor', [1 1 1], ...
    'ButtonPushedFcn', @(~,~) pararAnimacao());   % fora do 'ocupado': funciona durante a animacao
bPa.Layout.Row = 5; bPa.Layout.Column = 2;
bGr  = botao(g3, 6, [1 2], 'f) Graficos do relatorio (janela completa)', @graficosRelatorio, []);
ddScope = uidropdown(g3, 'Items', scopes, 'Value', scopes{1});
ddScope.Layout.Row = 7; ddScope.Layout.Column = [1 2];
bSc  = botao(g3, 8, 1, 'g) Abrir scope', @abrirScope, []);
bTodos = botao(g3, 8, 2, 'Abrir todos os scopes', @abrirTodosScopes, []);
cbSim = uicheckbox(g3, 'Text', 'Usar Simulink', 'Value', tem_simulink, 'FontColor', texto, 'Enable', onoff(tem_simulink));
cbSim.Layout.Row = 9; cbSim.Layout.Column = 1;
bTeste = botao(g3, 9, 2, 'Rodar testes', @rodarTestes, []);
bRec = botao(g3, 10, [1 2], 'Recriar modelo Simulink a partir do codigo', @recriarModelo, [.45 .35 .10]);
bAj  = botao(g3, 11, [1 2], 'Ajuda: o que falar em cada passo', @irAjuda, []);
botoes = [bDes bWs bSl bSim bAn bGr bSc bTodos bTeste bRec];

% ---- status
txtStatus = uitextarea(esq, 'Editable', 'off', 'FontSize', 11, 'Value', {''}, ...
    'BackgroundColor', [.08 .08 .09], 'FontColor', [.85 .95 .85]);

% =========================== LADO DIREITO ===========================
tg = uitabgroup(root);
tab3  = uitab(tg, 'Title', 'Plataforma 3D');   ax3 = eixo(tab3);
tabW  = uitab(tg, 'Title', 'Espaco de trabalho'); axW = eixo(tabW);
tabL  = uitab(tg, 'Title', 'Pernas L');          axL = eixo(tabL);
tabV  = uitab(tg, 'Title', 'Velocidade e aceleracao');
gV = uigridlayout(tabV, [2 1]); axVd = uiaxes(gV); axVdd = uiaxes(gV);
tabE  = uitab(tg, 'Title', 'Erro');              axE = eixo(tabE);
tabP  = uitab(tg, 'Title', 'Pose do disco');
gP = uigridlayout(tabP, [2 1]); axPp = uiaxes(gP); axPa = uiaxes(gP);
tabF  = uitab(tg, 'Title', 'Forcas');            axF = eixo(tabF);
tabT  = uitab(tg, 'Title', 'Termos da dinamica'); axT = eixo(tabT);
tabR  = uitab(tg, 'Title', 'Lambda e Phi');
gR = uigridlayout(tabR, [2 1]); axLam = uiaxes(gR); axPhi = uiaxes(gR);
tabAj = uitab(tg, 'Title', 'Ajuda');
gA = uigridlayout(tabAj, [1 1]);
txtAjuda = uitextarea(gA, 'Editable', 'off', 'FontSize', 13, 'Value', textoAjuda());

ajustarLayout();
try, fig.SizeChangedFcn = @(~,~) ajustarLayout(); catch, end
atualizarPar(); trocouSuperficie(); desenhar();
status('Pronto. Siga os botoes a) -> g) na ordem.');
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
        desc = {'Caminho sobre um plano inclinado de 12 graus; ferramenta normal ao plano.', ...
                'Caminho sobre a calota inferior de um elipsoide; normal varia ao longo do caminho.', ...
                'Caminho sobre uma superficie ondulada z = f(x,y) qualquer.'};
        lbSup.Text = sprintf('%s  Duracao: %.1f s (polinomio de 5a ordem).', desc{tp.tipo}, tp.Ttotal);
        res = []; tr = [];
    end

    function desenhar(~, ~)
        cla(ax3, 'reset');
        stewart_desenhar(ax3, par.X_home, par);
        title(ax3, 'Stewart 6-UPS: base (cinza), disco (azul), cilindro + haste em cada perna');
        mostrarAba(tab3);
        status('Desenho simples: base fixa, disco movel, 6 pernas prismaticas (juntas U na base, S no disco).');
    end

    function espacoTrabalho(~, ~)
        status('Calculando o espaco de trabalho (grade 31x31x31)...');
        trW = stewart_trajetoria(ddSup.Value, par, struct('dt', 0.01));
        cla(axW, 'reset'); legend(axW, 'off');
        ws = stewart_workspace(par, [0;0;0], axW, trW);
        mostrarAba(tabW);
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
        status(sprintf('Simulando "%s" (%s)... aguarde.', ddSup.Value, modo));
        [res, tr] = stewart_executar(ddSup.Value, par, cbSim.Value);
        p = par; p.traj = tr.par_traj;
        assignin('base', 'res', res); assignin('base', 'tr', tr); assignin('base', 'par', p);
        plotarResultados();
        e = res.Lref - res.L;
        status(sprintf(['Simulacao concluida. Erro final max = %.2e m; |Phi| max = %.1e; ' ...
            'diferenca F controlador x calculada (fim) = %.1e N.'], ...
            max(abs(e(:,end))), max(abs(res.Phi(:))), max(abs(res.F(:,end) - res.Fcalc(:,end)))));
        nomes = fieldnames(res.termos); txt = 'Pico dos termos [N]:';
        for j = 1:numel(nomes)
            txt = sprintf('%s %s %.3g;', txt, nomes{j}, max(abs(res.termos.(nomes{j})(:))));
        end
        status(txt);
        status('Variaveis res, tr e par foram para o Workspace do MATLAB.');
        animar();
    end

    function animar(~, ~)
        if isempty(res), status('Clique em SIMULAR antes da animacao.'); return; end
        parar = false; mostrarAba(tab3);
        cla(ax3, 'reset'); hold(ax3, 'on');
        S = tr.superficie;
        [xs, ys] = meshgrid(linspace(S.lim(1), S.lim(2), 40), linspace(S.lim(3), S.lim(4), 40));
        surf(ax3, xs, ys, S.f(xs, ys), 'FaceAlpha', 0.30, 'EdgeColor', 'none', 'FaceColor', [0.6 0.8 0.6]);
        N = numel(res.t); Pt = zeros(3, N);
        for k = 1:N, Pt(:,k) = res.X(1:3,k) + bl_rotacao(res.X(4:6,k))*par.e; end
        % pose inicial "fantasma" (contorno do disco) para comparar com a atual
        ang = linspace(0, 2*pi, 61); R0 = bl_rotacao(res.X(4:6,1));
        c0 = res.X(1:3,1) + R0*[1.15*par.rp*cos(ang); 1.15*par.rp*sin(ang); zeros(size(ang))];
        hIni = plot3(ax3, c0(1,:), c0(2,:), c0(3,:), ':', 'Color', [.4 .4 .4], 'LineWidth', 1.5);
        hDes = plot3(ax3, tr.P_tcp(1,:), tr.P_tcp(2,:), tr.P_tcp(3,:) + 0.002, 'k--', 'LineWidth', 2.5);
        rastro = plot3(ax3, nan, nan, nan, 'r-', 'LineWidth', 3);
        hd = stewart_desenhar(ax3, res.X(:,1), par);
        ponta = plot3(ax3, Pt(1,1), Pt(2,1), Pt(3,1), 'o', 'MarkerSize', 9, ...
            'MarkerFaceColor', [1 .2 .2], 'MarkerEdgeColor', 'k');
        legend(ax3, [hDes rastro ponta hIni], {'trajetoria desejada', 'caminho real da ferramenta', ...
            'ferramenta (TCP)', 'disco na pose inicial'}, 'Location', 'northeastoutside');
        status('Animacao em tempo real: tracejado = desejado, vermelho = caminho da ferramenta.');
        t0 = tic; k = 1;
        while k < N
            if parar || ~isvalid(ax3), break; end
            k = find(res.t >= res.t(1) + toc(t0), 1);           % quadro do tempo atual
            if isempty(k), k = N; end
            stewart_desenhar(ax3, res.X(:,k), par, hd);
            set(rastro, 'XData', Pt(1,1:k), 'YData', Pt(2,1:k), 'ZData', Pt(3,1:k));
            set(ponta, 'XData', Pt(1,k), 'YData', Pt(2,k), 'ZData', Pt(3,k));
            title(ax3, sprintf('%s   t = %.2f s   (\\psi = %.0f graus)', S.nome, res.t(k), rad2deg(res.X(6,k))));
            drawnow;
        end
    end

    function pararAnimacao()
        parar = true;
        status('Animacao parada.');
    end

    function irAjuda(~, ~)
        mostrarAba(tabAj);
    end

    function graficosRelatorio(~, ~)
        if isempty(res), status('Clique em SIMULAR primeiro.'); return; end
        stewart_graficos(res, tr, par, tr.superficie.nome);
        status('Janela "Resultados" aberta (uma aba por grafico, cada perna separada).');
    end

    function abrirScope(~, ~)
        if ~cbSim.Value || ~bdIsLoaded('stewart_EL')
            status('Abra o modelo (botao c) e simule (botao d) antes de abrir os scopes.'); return;
        end
        open_system(['stewart_EL/' ddScope.Value]);
    end

    function abrirTodosScopes(~, ~)
        if ~cbSim.Value || ~bdIsLoaded('stewart_EL')
            status('Abra o modelo (botao c) e simule (botao d) antes de abrir os scopes.'); return;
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

% =========================== GRAFICOS ===========================
    function plotarResultados()
        t = res.t(:);
        cores = lines(6);
        legP = arrayfun(@(i) sprintf('perna %d', i), 1:6, 'UniformOutput', false);
        refInterp = @(M) interp1(tr.t(:), M.', t, 'linear', 'extrap');

        duas(axL, t, res.Lref.', res.L.', cores, 'L [m]', 'Comprimento das pernas: tracejado = desejado, cheio = obtido');
        duas(axVd, t, refInterp(tr.Ld), res.qd(7:12,:).', cores, 'dL/dt [m/s]', 'Velocidade das pernas (tracejado = desejado)');
        duas(axVdd, t, refInterp(tr.Ldd), res.qdd(7:12,:).', cores, 'd^2L/dt^2 [m/s^2]', 'Aceleracao das pernas (tracejado = desejado)');

        cla(axE, 'reset');
        plot(axE, t, 1e3*(res.Lref - res.L).', 'LineWidth', 1.2); grid(axE, 'on');
        xlabel(axE, 't [s]'); ylabel(axE, 'erro L_{ref} - L [mm]');
        title(axE, sprintf('Erro de cada perna (ts = %.2f s, criterio %g%%, Kp = %.1f, Kd = %.2f)', ...
            par.ctrl.ts, 100*par.ctrl.criterio, par.ctrl.Kp, par.ctrl.Kd));
        hold(axE, 'on'); xline(axE, par.ctrl.ts, 'b--', 't_s');
        legend(axE, legP, 'Location', 'eastoutside');

        Xr = refInterp(tr.X); esc = [1 1 1 180/pi 180/pi 180/pi];
        cxyz = lines(3);
        duas(axPp, t, Xr(:,1:3), res.Xcd(1:3,:).', cxyz, 'posicao [m]', 'Posicao do disco: tracejado = desejado, cheio = cinematica direta');
        legend(axPp, {'x','y','z'}, 'Location', 'eastoutside');
        duas(axPa, t, Xr(:,4:6).*esc(4:6), (res.Xcd(4:6,:).*esc(4:6).').', cxyz, 'angulo [graus]', 'Orientacao (\phi, \theta, \psi)');
        legend(axPa, {'\phi','\theta','\psi'}, 'Location', 'eastoutside');

        duas(axF, t, res.Fcalc.', res.F.', cores, 'F [N]', 'Forca: tracejado = calculada (din. inversa), cheio = saida do controlador');
        legend(axF, legP, 'Location', 'eastoutside');

        cla(axT, 'reset'); hold(axT, 'on');
        nomes = {'inercial','centrifugo','coriolis','atrito','gravitacional'};
        ct = [0 0.45 0.74; 0.85 0.33 0.10; 0.93 0.69 0.13; 0.49 0.18 0.56; 0 0 0];
        for j = 1:5
            plot(axT, t, max(abs(res.termos.(nomes{j})), [], 1) + 1e-12, 'Color', ct(j,:), 'LineWidth', 1.4);
        end
        set(axT, 'YScale', 'log'); grid(axT, 'on');
        xlabel(axT, 't [s]'); ylabel(axT, 'max_i |termo| [N]');
        title(axT, 'Contribuicao de cada termo na forca das pernas');
        legend(axT, {'inercial','centrifugo','Coriolis','atrito viscoso','gravitacional'}, 'Location', 'eastoutside');

        cla(axLam, 'reset'); plot(axLam, t, res.lambda.', 'LineWidth', 1.1); grid(axLam, 'on');
        ylabel(axLam, '\lambda_i [N/m]'); title(axLam, 'Multiplicadores de Lagrange');
        cla(axPhi, 'reset'); semilogy(axPhi, t, max(abs(res.Phi), [], 1) + 1e-18, 'k'); grid(axPhi, 'on');
        xlabel(axPhi, 't [s]'); ylabel(axPhi, 'max |\Phi_i| [m^2]'); title(axPhi, '6 restricoes de fechamento (devem ficar ~0)');
    end

% =========================== AUXILIARES ===========================
    function ajustarLayout()
        % alturas e fontes proporcionais ao tamanho ATUAL da janela
        if ~isvalid(fig), return; end
        pf = fig.Position; W = pf(3); H = pf(4);
        u = floor((H - 230)/19);                % 19 "linhas" na coluna da esquerda
        u = min(28, max(19, u));
        fs = 10 + (u >= 23) + (u >= 27);        % 10, 11 ou 12 pt
        root.ColumnWidth = {round(min(360, max(250, 0.27*W))), '1x'};
        esq.RowHeight = {u+2, 3*u+30, 4*u+40, 11*u+60, '1x'};
        g1.RowHeight = {u, '1x'};
        g2.RowHeight = {u, u, u, '1x'}; g2.RowSpacing = 3;
        g2.ColumnWidth = {round(0.5*root.ColumnWidth{1}), '1x'};
        g3.RowHeight = repmat({u}, 1, 11); g3.RowSpacing = 3;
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
        txtAjuda.FontSize = fs + 1;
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

    function mostrarAba(aba)
        tg.SelectedTab = aba;
    end
end

% ---------------- funcoes locais (fora do app) ----------------
function ax = eixo(pai)
g = uigridlayout(pai, [1 1]); g.Padding = [4 4 4 4];
ax = uiaxes(g);
end

function duas(ax, t, ref, obt, cores, ylab, tit)
cla(ax, 'reset'); hold(ax, 'on');
for i = 1:size(obt, 2)
    plot(ax, t, ref(:,i), '--', 'Color', cores(i,:), 'LineWidth', 1.6, 'HandleVisibility', 'off');
end
for i = 1:size(obt, 2)
    plot(ax, t, obt(:,i), '-', 'Color', cores(i,:), 'LineWidth', 1.1);
end
grid(ax, 'on'); xlabel(ax, 't [s]'); ylabel(ax, ylab); title(ax, tit);
end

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
'a) Desenho: Stewart 6-UPS. Base fixa, disco movel, 6 pernas prismaticas.'
'   Junta universal na base, esferica no disco. Ancoragens em pares (pernas alinhadas).'
''
'b) Espaco de trabalho: calculado ANTES da trajetoria. Um ponto vale se todas as pernas'
'   ficam dentro do curso [0.28, 0.72] m e o Jacobiano nao e singular (cond(J) < 200).'
''
'c) Simulink (diagrama do quadro): Clock -> Planejamento -> Cinematica Inversa ->'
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
'd) SIMULAR: roda o modelo; o controlador (torque calculado) segue a trajetoria.'
'   Ganhos automaticos: wn tal que o 2a ordem assente em ts (criterio 2% ou 5%),'
'   Kp = wn^2, Kd = 2 zeta wn.'
''
'e) Animacao: tracejado = desejado; vermelho = caminho real da ferramenta;'
'   referencial da ferramenta: vermelho = tangente, azul = normal, verde = normal x tangente.'
''
'f) Graficos: desejado x obtido (posicao, velocidade, aceleracao), erro,'
'   forca do controlador x forca calculada, termos (inercial, centrifugo, Coriolis,'
'   atrito, gravitacional), lambda e Phi.'
''
'g) Scopes do Simulink: os mesmos sinais vistos dentro do proprio modelo.'
};
end
