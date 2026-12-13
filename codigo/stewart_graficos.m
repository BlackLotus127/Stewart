function Fcalc = stewart_graficos(res, tr, par, rotulo)
% STEWART_GRAFICOS  Figuras exigidas no relatorio (v2 p.3):
%  1) trajetorias desejadas x obtidas (pernas: L, L_d, L_dd; disco: x..psi)
%  2) erro em cada junta (perna)
%  3) forca de controle do Simulink x forca calculada pela dinamica inversa
%  4) analise dos termos: inercial, centrifugo, Coriolis, atrito, gravitacional
%  5) multiplicadores de Lagrange e restricoes Phi (deriva numerica)
if nargin < 4, rotulo = ''; end
t = res.t(:).';
ref = @(M) interp_linhas(tr.t, M, t);
Lr = ref(tr.L); Ldr = ref(tr.Ld); Lddr = ref(tr.Ldd); Xr = ref(tr.X);

% Forca calculada: dinamica inversa ao longo da trajetoria DESEJADA
Fcalc = zeros(6, numel(t));
Xdr = ref(tr.Xd); Xddr = ref(tr.Xdd);
for k = 1:numel(t)
    [q, qd, qdd] = stewart_estado_completo(Xr(:,k), Xdr(:,k), Xddr(:,k), par);
    Fcalc(:,k) = stewart_dinamica_inversa(q, qd, qdd, par);
end

pares = {res.L, Lr, 'L_%d [m]', 'Comprimento das pernas (desejado x obtido)';
         res.qd(7:12,:), Ldr, 'dL_%d/dt [m/s]', 'Velocidade das pernas';
         res.qdd(7:12,:), Lddr, 'd^2L_%d/dt^2 [m/s^2]', 'Aceleracao das pernas'};
for f = 1:3
    figura(sprintf('%s %s', rotulo, pares{f,4}));
    for i = 1:6
        subplot(3,2,i);
        plot(t, pares{f,2}(i,:), 'k--', 'LineWidth', 1.6); hold on
        plot(t, pares{f,1}(i,:), 'Color', [0.85 0.33 0.10], 'LineWidth', 1.2);
        grid on; ylabel(sprintf(pares{f,3}, i)); xlabel('t [s]');
        if i == 1, legend('desejado', 'obtido (Simulink)', 'Location', 'best'); end
    end
    sgtitle_compat(sprintf('%s - %s', pares{f,4}, rotulo));
end

nomesX = {'x [m]','y [m]','z [m]','\phi [graus]','\theta [graus]','\psi [graus]'};
esc = [1 1 1 180/pi 180/pi 180/pi];
figura([rotulo ' Pose do disco']);
for i = 1:6
    subplot(3,2,i);
    plot(t, esc(i)*Xr(i,:), 'k--', 'LineWidth', 1.6); hold on
    plot(t, esc(i)*res.X(i,:), 'Color', [0 0.45 0.74], 'LineWidth', 1.2);
    grid on; ylabel(nomesX{i}); xlabel('t [s]');
    if i == 1, legend('desejado', 'obtido', 'Location', 'best'); end
end
sgtitle_compat(['Pose do disco (desejada x obtida) - ' rotulo]);

figura([rotulo ' Erro']);
e = Lr - res.L;
subplot(2,1,1); plot(t, 1e3*e, 'LineWidth', 1.2); grid on
ylabel('erro L_{ref} - L [mm]'); legend(arrayfun(@(i) sprintf('perna %d', i), 1:6, 'UniformOutput', false), 'Location', 'eastoutside');
title(sprintf('Erro em cada perna  (ts = %.2f s, criterio %g%%, Kp = %.1f, Kd = %.2f)', ...
    par.ctrl.ts, 100*par.ctrl.criterio, par.ctrl.Kp, par.ctrl.Kd));
subplot(2,1,2); semilogy(t, max(abs(e), [], 1) + 1e-15, 'k', 'LineWidth', 1.2); grid on
hold on; yl = par.ctrl.criterio*max(abs(e(:,1)));
plot(t([1 end]), [yl yl], 'r--'); plot(par.ctrl.ts*[1 1], [1e-12 1], 'b--');
ylabel('max_i |e_i| [m]'); xlabel('t [s]'); legend('max |erro|', 'faixa do criterio', 't_s pedido');

figura([rotulo ' Forcas']);
for i = 1:6
    subplot(3,2,i);
    plot(t, Fcalc(i,:), 'k--', 'LineWidth', 1.6); hold on
    plot(t, res.F(i,:), 'Color', [0.47 0.67 0.19], 'LineWidth', 1.2);
    grid on; ylabel(sprintf('F_%d [N]', i)); xlabel('t [s]');
    if i == 1, legend('calculada (din. inversa)', 'saida do controlador (Simulink)', 'Location', 'best'); end
end
sgtitle_compat(['Forca nos atuadores - ' rotulo]);

figura([rotulo ' Termos da dinamica']);
nomes = {'inercial','centrifugo','coriolis','atrito','gravitacional'};
cores = [0 0.45 0.74; 0.85 0.33 0.10; 0.93 0.69 0.13; 0.49 0.18 0.56; 0 0 0];
for i = 1:6
    subplot(3,2,i); hold on
    for j = 1:5
        plot(t, res.termos.(nomes{j})(i,:), 'Color', cores(j,:), 'LineWidth', 1.2);
    end
    grid on; ylabel(sprintf('perna %d [N]', i)); xlabel('t [s]');
    if i == 1, legend('inercial','centrifugo','Coriolis','atrito viscoso','gravitacional', 'Location', 'best'); end
end
sgtitle_compat(['Contribuicao de cada termo na forca - ' rotulo]);
fprintf('\nPico de cada termo (max sobre pernas e tempo) - %s\n', rotulo);
for j = 1:5
    fprintf('  %-14s %10.4g N\n', nomes{j}, max(abs(res.termos.(nomes{j})(:))));
end

figura([rotulo ' Lambda e Phi']);
subplot(2,1,1); plot(t, res.lambda, 'LineWidth', 1.1); grid on
ylabel('\lambda_i [N/m]'); title('Multiplicadores de Lagrange (esforcos de restricao)');
subplot(2,1,2); semilogy(t, max(abs(res.Phi), [], 1) + 1e-18, 'k'); grid on
ylabel('max |\Phi_i| [m^2]'); xlabel('t [s]'); title('Restricoes de fechamento (devem ficar ~0)');
end

function figura(nome)
% Tamanho proporcional a resolucao do monitor (v2: telas menores / Mac)
tela = get(0, 'ScreenSize');
w = 0.8*tela(3); h = 0.8*tela(4);
figure('Name', nome, 'NumberTitle', 'off', 'Position', [tela(3)*0.1 tela(4)*0.08 w h]);
end

function sgtitle_compat(s)
if exist('sgtitle', 'file') || exist('sgtitle', 'builtin')
    sgtitle(s);
else
    annotation('textbox', [0 0.95 1 0.05], 'String', s, 'EdgeColor', 'none', ...
        'HorizontalAlignment', 'center', 'FontWeight', 'bold');
end
end

function V = interp_linhas(tt, M, t)
V = interp1(tt(:), M.', t(:), 'linear', 'extrap').';
end
