function [fig, nova_aba] = stewart_figura(nome, larg, alt)
% STEWART_FIGURA  Janela com tamanho ajustado a resolucao do monitor
% (v2 p.3: ler a resolucao e caber em telas menores, ex. notebook/Mac).
%   [fig, nova_aba] = stewart_figura(nome, larg, alt)
%   larg, alt : tamanho desejado em pixels (padrao 960 x 640). A janela
%               nunca passa de 70% da largura e 75% da altura da tela e
%               fica centralizada no monitor principal.
%   T = stewart_figura()  -> area util do monitor (T.pos, T.esc)
%   nova_aba(titulo) devolve um container (aba) para os eixos. Sem
%   suporte a abas (ex. Octave antigo), devolve uma nova janela.
%
% ---------------- TEORIA E METODO USADOS ----------------
% TEORIA : nenhuma; ajuste das janelas a resolucao da tela (orientacoes do
%          professor).
% ---------------------------------------------------------
if nargin == 0                      % stewart_figura() -> so a area util da tela
    fig = stewart_tela(); return;
end
if nargin < 2 || isempty(larg), larg = 960; end
if nargin < 3 || isempty(alt),  alt  = 640; end
T = stewart_tela(); tela = T.pos;
w = min(larg, 0.70*tela(3));
h = min(alt,  0.75*tela(4));
pos = [tela(1) + (tela(3) - w)/2, tela(2) + (tela(4) - h)/2, w, h];
fig = figure('Name', nome, 'NumberTitle', 'off', 'Units', 'pixels', 'Position', pos);
try, set(fig, 'DefaultAxesFontSize', max(7, round(10*T.esc))); catch, end   % fonte proporcional a tela

% O grupo de abas so e criado quando a 1a aba e pedida: se ele existisse
% sempre, cobriria eixos desenhados direto na janela (ex.: animacao).
nova_aba = @(titulo) criar_aba(fig, titulo, nome, w, h);
end

function c = criar_aba(fig, titulo, nome, w, h)
tg = [];
if ishandle(fig)
    tg = getappdata(fig, 'grupo_abas');
    if isempty(tg) && ~isappdata(fig, 'aba_usada')
        try
            tg = uitabgroup(fig, 'Units', 'normalized', 'Position', [0 0 1 1]);
            setappdata(fig, 'grupo_abas', tg);
        catch
            tg = [];
        end
    end
end
if ~isempty(tg) && ishandle(tg)
    c = uitab(tg, 'Title', titulo);
    if ishandle(fig), figure(fig); end
elseif ishandle(fig) && ~isappdata(fig, 'aba_usada')
    setappdata(fig, 'aba_usada', true);       % sem abas: 1a "aba" = a propria janela
    set(fig, 'Name', [nome ' - ' titulo]); c = fig;
else
    c = stewart_figura([nome ' - ' titulo], w, h);
end
end

%% ======================================================================
%% Tela do computador (antes stewart_tela.m)
%% ======================================================================
function T = stewart_tela()
% STEWART_TELA  Le a tela do computador (qualquer marca, resolucao ou
% escala de DPI) e devolve a area util do monitor principal em pixels.
%   T.pos   = [x y largura altura] do monitor principal
%   T.esc   = fator de escala em relacao a uma tela de referencia 1440x900
%             (limitado a 0.6 .. 1.2), usado para fontes e alturas
% Em Windows/Mac com escala de exibicao (125%, 150%, Retina) o MATLAB ja
% informa pixels logicos, entao os tamanhos ficam proporcionais.
unid = get(groot, 'Units');
set(groot, 'Units', 'pixels');
pos = get(groot, 'ScreenSize');
try
    mp = get(groot, 'MonitorPositions');     % varios monitores: usa o principal
    if ~isempty(mp), pos = mp(1,:); end
catch
end
set(groot, 'Units', unid);
if numel(pos) < 4 || pos(3) < 400 || pos(4) < 300
    pos = [1 1 1280 720];                    % valor seguro (ex.: sem monitor)
end
T.pos = pos;
T.esc = min(1.2, max(0.6, min(pos(3)/1440, pos(4)/900)));
end
