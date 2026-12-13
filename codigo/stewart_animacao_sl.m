function stewart_animacao_sl(t, q, par)
% STEWART_ANIMACAO_SL  Desenho da plataforma chamado PELO SIMULINK, a cada
% passo, pelo bloco "Animacao 3D" do modelo stewart_EL (bloco_animacao).
% A pose vem do sinal q que sai dos integradores do Simulink: aqui nao ha
% nenhuma conta de cinematica/dinamica, so o desenho.
%  - redesenha a cada 0.04 s de tempo simulado (25 quadros/s);
%  - segura o Simulink em TEMPO REAL (1 s simulado = 1 s na tela).
persistent fig ax h rastro ponta Ptcp tdes t0 tant tit nome
q = q(:);
novo = isempty(fig) || ~ishandle(fig) || isempty(tant) || t < tant;
if novo
    tipos = {'plano', 'elipsoide', 'livre'};
    trd = stewart_trajetoria(tipos{par.traj.tipo}, par, struct('dt', 0.02));
    nome = trd.superficie.nome;
    fig = findobj(0, 'Type', 'figure', 'Tag', 'stewart_animacao_simulink');
    if isempty(fig)
        fig = stewart_figura('Animacao 3D (Simulink)', 820, 680);
        set(fig, 'Tag', 'stewart_animacao_simulink');
    else
        fig = fig(1); clf(fig); figure(fig);
    end
    set(fig, 'Name', ['Animacao 3D (Simulink) - ' nome]);
    ax = axes('Parent', fig); hold(ax, 'on');
    S = trd.superficie;
    [xs, ys] = meshgrid(linspace(S.lim(1), S.lim(2), 40), linspace(S.lim(3), S.lim(4), 40));
    surf(ax, xs, ys, S.f(xs, ys), 'FaceAlpha', 0.30, 'EdgeColor', 'none', 'FaceColor', [0.6 0.8 0.6]);
    hDes = plot3(ax, trd.P_tcp(1,:), trd.P_tcp(2,:), trd.P_tcp(3,:) + 0.002, 'k--', 'LineWidth', 2.5);
    rastro = plot3(ax, nan, nan, nan, 'r-', 'LineWidth', 3);
    h = stewart_desenhar(ax, q(1:6), par);
    P = q(1:3) + bl_rotacao(q(4:6))*par.e;
    ponta = plot3(ax, P(1), P(2), P(3), 'o', 'MarkerSize', 9, 'MarkerFaceColor', [1 .2 .2], 'MarkerEdgeColor', 'k');
    legend(ax, [hDes rastro ponta], {'trajetoria desejada', 'caminho real (Simulink)', 'ferramenta (TCP)'}, ...
        'Location', 'northeastoutside');
    tit = title(ax, '');
    Ptcp = zeros(3, 0); tdes = -inf; t0 = tic;
end
tant = t;
P = q(1:3) + bl_rotacao(q(4:6))*par.e;
Ptcp(:, end+1) = P;
fim = t >= par.traj.Ttotal - 1e-9;
if t - tdes < 0.04 && ~fim, return; end
tdes = t;
if ~ishandle(ax), return; end
stewart_desenhar(ax, q(1:6), par, h);
set(rastro, 'XData', Ptcp(1,:), 'YData', Ptcp(2,:), 'ZData', Ptcp(3,:));
set(ponta, 'XData', P(1), 'YData', P(2), 'ZData', P(3));
set(tit, 'String', sprintf('%s   t = %.2f s  (Simulink)', nome, t));
espera = t - toc(t0);                % mantem 1 s simulado = 1 s real
if espera > 0, pause(espera); else, drawnow; end
end
