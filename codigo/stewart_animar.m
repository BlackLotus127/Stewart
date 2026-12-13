function stewart_animar(res, tr, par, passo)
% STEWART_ANIMAR  Animacao do desenho simples com a superficie, o caminho
% do TCP e o referencial da ferramenta (tangente, y, normal).
if nargin < 4, passo = 40; end
fig = stewart_figura(['Animacao - ' tr.superficie.nome], 800, 650);
ax = axes('Parent', fig); hold(ax, 'on');
S = tr.superficie;
[xs, ys] = meshgrid(linspace(S.lim(1), S.lim(2), 40), linspace(S.lim(3), S.lim(4), 40));
surf(ax, xs, ys, S.f(xs, ys), 'FaceAlpha', 0.35, 'EdgeColor', 'none', 'FaceColor', [0.6 0.8 0.6]);
plot3(ax, tr.P_tcp(1,:), tr.P_tcp(2,:), tr.P_tcp(3,:), 'k--', 'LineWidth', 1.5);
Ptcp_obt = zeros(3, numel(res.t));
for k = 1:numel(res.t)
    R = bl_rotacao(res.X(4:6,k)); Ptcp_obt(:,k) = res.X(1:3,k) + R*par.e;
end
rastro = plot3(ax, nan, nan, nan, 'r-', 'LineWidth', 2);
h = stewart_desenhar(ax, res.X(:,1), par);
title(ax, S.nome);
for k = 1:passo:numel(res.t)
    if ~ishandle(ax), return; end
    stewart_desenhar(ax, res.X(:,k), par, h);
    set(rastro, 'XData', Ptcp_obt(1,1:k), 'YData', Ptcp_obt(2,1:k), 'ZData', Ptcp_obt(3,1:k));
    title(ax, sprintf('%s   t = %.2f s', S.nome, res.t(k)));
    drawnow;
end
if ishandle(ax)      % garante o ultimo quadro
    k = numel(res.t);
    stewart_desenhar(ax, res.X(:,k), par, h);
    set(rastro, 'XData', Ptcp_obt(1,:), 'YData', Ptcp_obt(2,:), 'ZData', Ptcp_obt(3,:));
    title(ax, sprintf('%s   t = %.2f s', S.nome, res.t(k)));
    drawnow;
end
end
