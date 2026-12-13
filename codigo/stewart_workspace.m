function ws = stewart_workspace(par, eta, ax, tr)
% STEWART_WORKSPACE  Espaco de trabalho translacional do TCP, calculado
% ANTES da trajetoria (v2 p.3), para uma orientacao fixa eta (corte).
%
% Um ponto e alcancavel se, com a orientacao eta, todas as pernas ficam
% dentro dos cursos [Lmin, Lmax] e o Jacobiano nao e singular
% (numero de condicao < 200). Amostragem em grade 3D.
%   ws = stewart_workspace(par)                  -> calcula
%   ws = stewart_workspace(par, eta, ax)         -> calcula e desenha em ax
%   ws = stewart_workspace(par, eta, ax, tr)     -> desenha tambem o TCP da trajetoria
if nargin < 2 || isempty(eta), eta = [0;0;0]; end
R = stewart_rotacao(eta);
n = 31;
xs = linspace(-0.30, 0.30, n); ys = xs; zs = linspace(0.15, 0.85, n);
[Xg, Yg, Zg] = ndgrid(xs, ys, zs);
ptcp = [Xg(:) Yg(:) Zg(:)].';
ok = false(1, size(ptcp,2));
for k = 1:size(ptcp,2)
    Xp = [ptcp(:,k) - R*par.e; eta(:)];
    [L, ~, ~, J] = stewart_cinematica_inversa(Xp, [], [], par);
    if all(L >= par.Lmin) && all(L <= par.Lmax) && Xp(3) > 0.05
        ok(k) = cond(J) < 200;
    end
end
ws.pontos = ptcp(:, ok);
ws.eta = eta;
ws.grade = struct('x', xs, 'y', ys, 'z', zs, 'ok', reshape(ok, n, n, n));
ws.volume = nnz(ok)*(xs(2)-xs(1))*(ys(2)-ys(1))*(zs(2)-zs(1));

if nargin >= 3 && ~isempty(ax)
    hold(ax, 'on');
    P = ws.pontos.'; hs = []; nomes = {};
    desenhou = false;
    if exist('boundary', 'file') == 2 || exist('boundary', 'builtin') == 5
        try
            kb = boundary(P(:,1), P(:,2), P(:,3), 0.6);
            hs(end+1) = trisurf(kb, P(:,1), P(:,2), P(:,3), 'Parent', ax, 'FaceColor', [0.30 0.60 0.90], ...
                'FaceAlpha', 0.25, 'EdgeColor', 'none');
            nomes{end+1} = 'Fronteira do workspace'; desenhou = true;
        catch
        end
    end
    if ~desenhou
        hs(end+1) = plot3(ax, P(:,1), P(:,2), P(:,3), '.', 'Color', [0.30 0.60 0.90], 'MarkerSize', 4);
        nomes{end+1} = 'Pontos alcancaveis';
    end
    if nargin >= 4 && ~isempty(tr)
        hs(end+1) = plot3(ax, tr.P_tcp(1,:), tr.P_tcp(2,:), tr.P_tcp(3,:), 'r-', 'LineWidth', 2.5);
        nomes{end+1} = 'Trajetoria do TCP';
    end
    hs(end+1) = plot3(ax, par.B(1,[1:6 1]), par.B(2,[1:6 1]), par.B(3,[1:6 1]), 'k-', 'LineWidth', 1.5);
    nomes{end+1} = 'Ancoragens da base';
    axis(ax, 'equal'); grid(ax, 'on'); view(ax, 35, 20);
    xlabel(ax, 'x [m]'); ylabel(ax, 'y [m]'); zlabel(ax, 'z [m]');
    title(ax, sprintf('Workspace do TCP (orientacao fixa, \\eta = [%g %g %g] graus)  V = %.4f m^3', ...
        rad2deg(eta), ws.volume));
    legend(ax, hs, nomes, 'Location', 'northeastoutside');
end
end
