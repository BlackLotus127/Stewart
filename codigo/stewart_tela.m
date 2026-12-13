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
