function ws = stewart_workspace(par, eta, ax, tr)
% STEWART_WORKSPACE  Espaco de trabalho translacional do TCP, calculado
% ANTES da trajetoria (v2 p.3), para uma orientacao fixa eta.
%
% Para cada ponto de uma grade 3D calcula-se a MARGEM DE CURSO
%   m = min_i min(L_i - Lmin, Lmax - L_i)        [m]
% (m > 0: todas as pernas dentro do curso; m = 0: alguma perna no fim de
% curso). Pontos perto de singularidade (cond(J) > 200) recebem m < 0.
% A fronteira do workspace e a superficie m = 0 (isosuperficie da funcao
% continua m), por isso a borda sai lisa e bem definida.
%
%   ws = stewart_workspace(par)                -> so calcula
%   ws = stewart_workspace(par, eta, ax)       -> calcula e desenha em ax
%   ws = stewart_workspace(par, eta, ax, tr)   -> desenha tambem a trajetoria
%                                                 e um corte na altura dela
if nargin < 2 || isempty(eta), eta = [0;0;0]; end
R = bl_rotacao(eta);
z6 = zeros(6,1);
n = 41;
xs = linspace(-0.48, 0.48, n); ys = xs; zs = linspace(0.15, 0.85, n);
[Xg, Yg, Zg] = meshgrid(xs, ys, zs);          % formato do isosurface
M = -0.05*ones(size(Xg));
for k = 1:numel(Xg)
    Xp = [[Xg(k); Yg(k); Zg(k)] - R*par.e; eta(:)];
    [L, ~, ~, J] = bl_ci(Xp, z6, z6, par);
    m = min(min(L - par.Lmin, par.Lmax - L));
    if m > 0 && cond(J) > 200, m = -1e-3; end
    M(k) = m;
end
% borda da grade fora do workspace -> fronteira sempre fechada
M([1 end],:,:) = -0.05; M(:,[1 end],:) = -0.05; M(:,:,[1 end]) = -0.05;
ok = M > 0;
ws.pontos = [Xg(ok) Yg(ok) Zg(ok)].';
ws.eta = eta;
ws.grade = struct('x', xs, 'y', ys, 'z', zs, 'margem', M);
ws.volume = nnz(ok)*(xs(2)-xs(1))*(ys(2)-ys(1))*(zs(2)-zs(1));
ws.margem_max = max(M(:));
if nargin >= 4 && ~isempty(tr)
    ws.margem_trajetoria = min(min(min(tr.L - par.Lmin, par.Lmax - tr.L)));
end

if nargin < 3 || isempty(ax), return; end
hold(ax, 'on');
hs = []; nomes = {};

% 1) fronteira: isosuperficie m = 0
fv = isosurface(Xg, Yg, Zg, M, 0);
hs(end+1) = patch(ax, 'Faces', fv.faces, 'Vertices', fv.vertices, ...
    'FaceColor', [0.30 0.60 0.90], 'EdgeColor', 'none', 'FaceAlpha', 0.18);
nomes{end+1} = 'Fronteira do workspace (fim de curso / singularidade)';

% 2) corte horizontal na altura da trajetoria, colorido pela margem
if nargin >= 4 && ~isempty(tr), zc = mean(tr.P_tcp(3,:)); else, zc = par.z_home + par.e(3); end
[~, kz] = min(abs(zs - zc));
Mc = M(:,:,kz); Mc(Mc <= 0) = NaN;
[Xc, Yc] = meshgrid(xs, ys);
hs(end+1) = surf(ax, Xc, Yc, zs(kz)*ones(size(Xc)), 1e3*Mc, 'EdgeColor', 'none');
nomes{end+1} = sprintf('Corte em z = %.2f m (cor = margem de curso)', zs(kz));
colormap(ax, jet(64));
cb = colorbar(ax);
ylabel(cb, 'margem ate o fim de curso [mm]');
caxis(ax, [0 1e3*ws.margem_max]);

% 3) trajetoria e base
if isfield(ws, 'margem_trajetoria')
    hs(end+1) = plot3(ax, tr.P_tcp(1,:), tr.P_tcp(2,:), tr.P_tcp(3,:), 'r-', 'LineWidth', 3);
    nomes{end+1} = 'Trajetoria do TCP';
end
hs(end+1) = plot3(ax, par.B(1,[1:6 1]), par.B(2,[1:6 1]), par.B(3,[1:6 1]), 'k-', 'LineWidth', 1.5);
nomes{end+1} = 'Ancoragens da base';

axis(ax, 'equal'); grid(ax, 'on'); view(ax, 35, 20);
xlim(ax, xs([1 end])); ylim(ax, ys([1 end])); zlim(ax, [0 zs(end)]);
xlabel(ax, 'x [m]'); ylabel(ax, 'y [m]'); zlabel(ax, 'z [m]');
tit = sprintf('Workspace do TCP (orientacao fixa \\eta = [%g %g %g] graus): V = %.4f m^3', rad2deg(eta), ws.volume);
if isfield(ws, 'margem_trajetoria')
    tit = sprintf('%s\nmenor margem de curso na trajetoria = %.0f mm', tit, 1e3*ws.margem_trajetoria);
end
title(ax, tit);
legend(ax, hs, nomes, 'Location', 'southoutside');
end
