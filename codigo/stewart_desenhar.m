function h = stewart_desenhar(ax, X, par, h, Rferr)
% STEWART_DESENHAR  Desenho simples da plataforma de Stewart (v2 p.1:
% "figuras simples / links simplificados").
%   h = stewart_desenhar(ax, X, par)        -> cria o desenho na pose X
%   h = stewart_desenhar(ax, X, par, h)     -> so atualiza (animacao)
%   Rferr (opcional) -> desenha o referencial da ferramenta
%       vermelho = tangente (x), verde = y = z x x, azul = normal (z)
% Base e disco: hexagonos preenchidos pelas ancoragens + circulo.
% Perna: cilindro (parte fixa, cinza escuro) + haste (parte movel, laranja).
X = X(:); p = X(1:3); R = stewart_rotacao(X(4:6));
A = p + R*par.P;                   % juntas esfericas em {0}
s = A - par.B; L = sqrt(sum(s.^2,1));
corpo = 0.55*par.Lmin(:).';        % comprimento visual do cilindro
C = par.B + s.*(corpo./L);         % fim do cilindro / inicio da haste
ang = linspace(0, 2*pi, 61);
discoB = [par.rb*1.15*cos(ang); par.rb*1.15*sin(ang); zeros(size(ang))];
discoP = p + R*[par.rp*1.15*cos(ang); par.rp*1.15*sin(ang); zeros(size(ang))];
tcp = p + R*par.e;
if nargin < 5, Rferr = R; end
esc = 0.08;

if nargin < 4 || isempty(h)
    hold(ax, 'on');
    h.base  = patch(ax, discoB(1,:), discoB(2,:), discoB(3,:), [0.55 0.55 0.58], 'FaceAlpha', 0.6, 'EdgeColor', 'k');
    h.disco = patch(ax, discoP(1,:), discoP(2,:), discoP(3,:), [0.25 0.45 0.85], 'FaceAlpha', 0.7, 'EdgeColor', 'k');
    for i = 1:6
        h.cil(i)  = plot3(ax, [par.B(1,i) C(1,i)], [par.B(2,i) C(2,i)], [par.B(3,i) C(3,i)], '-', 'Color', [0.2 0.2 0.2], 'LineWidth', 7);
        h.hast(i) = plot3(ax, [C(1,i) A(1,i)], [C(2,i) A(2,i)], [C(3,i) A(3,i)], '-', 'Color', [0.95 0.55 0.10], 'LineWidth', 3.5);
        h.txt(i)  = text(ax, par.B(1,i)*1.12, par.B(2,i)*1.12, 0.01, sprintf('%d', i), 'FontWeight', 'bold');
    end
    h.jB = plot3(ax, par.B(1,:), par.B(2,:), par.B(3,:), 'ko', 'MarkerFaceColor', 'w', 'MarkerSize', 6);
    h.jA = plot3(ax, A(1,:), A(2,:), A(3,:), 'ko', 'MarkerFaceColor', 'y', 'MarkerSize', 6);
    h.ferr = plot3(ax, [p(1) tcp(1)], [p(2) tcp(2)], [p(3) tcp(3)], 'k-', 'LineWidth', 3);
    cores = {'r', [0 0.6 0], 'b'};
    for j = 1:3
        h.eixo(j) = plot3(ax, tcp(1)+[0 esc*Rferr(1,j)], tcp(2)+[0 esc*Rferr(2,j)], tcp(3)+[0 esc*Rferr(3,j)], ...
            '-', 'Color', cores{j}, 'LineWidth', 2.5);
    end
    axis(ax, 'equal'); grid(ax, 'on'); view(ax, 35, 22);
    xlabel(ax, 'x [m]'); ylabel(ax, 'y [m]'); zlabel(ax, 'z [m]');
    lim = 1.3*par.rb; xlim(ax, [-lim lim]); ylim(ax, [-lim lim]); zlim(ax, [0 0.8]);
else
    set(h.disco, 'XData', discoP(1,:), 'YData', discoP(2,:), 'ZData', discoP(3,:));
    for i = 1:6
        set(h.cil(i),  'XData', [par.B(1,i) C(1,i)], 'YData', [par.B(2,i) C(2,i)], 'ZData', [par.B(3,i) C(3,i)]);
        set(h.hast(i), 'XData', [C(1,i) A(1,i)], 'YData', [C(2,i) A(2,i)], 'ZData', [C(3,i) A(3,i)]);
    end
    set(h.jA, 'XData', A(1,:), 'YData', A(2,:), 'ZData', A(3,:));
    set(h.ferr, 'XData', [p(1) tcp(1)], 'YData', [p(2) tcp(2)], 'ZData', [p(3) tcp(3)]);
    for j = 1:3
        set(h.eixo(j), 'XData', tcp(1)+[0 esc*Rferr(1,j)], 'YData', tcp(2)+[0 esc*Rferr(2,j)], ...
            'ZData', tcp(3)+[0 esc*Rferr(3,j)]);
    end
end
end
