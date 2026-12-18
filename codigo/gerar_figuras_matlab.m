function gerar_figuras_matlab(usar_simulink, pasta, arq_resultados)
% GERAR_FIGURAS_MATLAB  Roda as simulacoes do relatorio no Simulink e salva
% as figuras com o sufixo "-matlab", para comparar com as do Octave.
%
%   gerar_figuras_matlab              % Simulink, salva em docs/relatorio/Figuras
%   gerar_figuras_matlab(true, pasta) % escolhe a pasta de saida
%   gerar_figuras_matlab(true, pasta, arq)  % so redesenha, usando os
%       resultados ja salvos em arq (nao simula de novo)
%
% Simulacoes (mesmos valores do relatorio): ts = 0,25 s, criterio 2 %,
% zeta = 1, erro inicial de 4 mm em z.
%   1) plano inclinado, lei quintica          (figuras principais)
%   2) elipsoide e 3) superficie qualquer     (erro e singularidade)
%   4) plano com carga desconhecida de 0,4 kg (robustez)
%   5) plano com as leis cubica, 7a ordem e parabola-reta-parabola
% Figuras salvas: stewart-simulink, stewart-pernas-matlab, -pose-, -erro-,
% -forcas-, -termos-, -lambda-phi-, -singularidade-, -carga-, -leis-forca-.
% A cena 3D do Mechanics Explorer precisa ser capturada a mao.
%
% ---------------- TEORIA E METODO USADOS ----------------
% TEORIA : nenhuma conta nova; so registra os sinais dos blocos do modelo
%          stewart_EL (mesmas equacoes do relatorio).
% METODO : stewart_executar (sim do Simulink, ode4, 1 ms) e graficos.
% ---------------------------------------------------------
if nargin < 1 || isempty(usar_simulink), usar_simulink = true; end
aqui = fileparts(mfilename('fullpath'));
addpath(aqui, fullfile(aqui, 'blocos'));
if nargin < 2 || isempty(pasta), pasta = fullfile(aqui, '..', 'docs', 'relatorio', 'Figuras'); end
if ~exist(pasta, 'dir'), mkdir(pasta); end
arq_tmp = fullfile(tempdir, 'stewart_resultados_figuras.mat');

if nargin >= 3 && ~isempty(arq_resultados)
    S = load(arq_resultados); S = S.S;
else
    casos = {'plano', 0, 2; 'elipsoide', 0, 2; 'livre', 0, 2; 'plano', 0.4, 2; ...
             'plano', 0, 1; 'plano', 0, 3; 'plano', 0, 4};
    S = struct('sup', {}, 'carga', {}, 'lei', {}, 'res', {}, 'tr', {}, 'par', {});
    for c = 1:size(casos, 1)
        fprintf('Simulacao %d de %d: %s, carga %.1f kg, lei %d ...\n', c, size(casos,1), casos{c,:});
        par = parametros_stewart('carga', casos{c,2}, 'lei', casos{c,3});
        [res, tr] = stewart_executar(casos{c,1}, par, usar_simulink);
        S(c) = struct('sup', casos{c,1}, 'carga', casos{c,2}, 'lei', casos{c,3}, 'res', res, 'tr', tr, 'par', par);
    end
    save(arq_tmp, 'S');
    fprintf('Resultados salvos em %s (use como 3o argumento para so redesenhar).\n', arq_tmp);
end

if usar_simulink && exist('bdIsLoaded', 'file') && bdIsLoaded('stewart_EL')
    arq = fullfile(pasta, 'stewart-simulink.png');
    print('-sstewart_EL', '-dpng', '-r200', arq);
    fprintf('figura %s\n', arq);
end

figuras(S, pasta);
resumo(S);
fprintf(['\nFalta so capturar a mao o Mechanics Explorer (Win + Shift + S) e salvar como\n' ...
         '  %s\n'], fullfile(pasta, 'stewart-mechanics-explorer.png'));
end

%% ======================================================================
function figuras(S, pasta)
cl = lines(6); cs = [0 0.45 0.74; 0.85 0.33 0.10; 0.47 0.67 0.19; 0.49 0.18 0.56];
tits = {'Plano inclinado', 'Elipsoide', 'Superfície qualquer'};
pernas = {'perna 1','perna 2','perna 3','perna 4','perna 5','perna 6'};
A = S(1:3); r = A(1).res; tr = A(1).tr; par = A(1).par; t = r.t(:).';
ref = @(tr, M, t) interp1(tr.t(:), M.', t(:), 'linear', 'extrap').';
Lr = ref(tr, tr.L, t); Ldr = ref(tr, tr.Ld, t); Lddr = ref(tr, tr.Ldd, t); Xr = ref(tr, tr.X, t);

% pernas: L, dL/dt, d2L/dt2
f = nova();
Y = {r.L, r.qd(7:12,:), r.qdd(7:12,:)}; Yr = {Lr, Ldr, Lddr};
yl = {'L_i [m]', 'dL_i/dt [m/s]', 'd^2L_i/dt^2 [m/s^2]'};
for m = 1:3
    ax = subplot(3,1,m); hold(ax, 'on'); h = [];
    for i = 1:6, h(i) = plot(ax, t, Y{m}(i,:), 'Color', cl(i,:)); end
    for i = 1:6, plot(ax, t, Yr{m}(i,:), 'k--', 'LineWidth', 0.9); end
    grid(ax, 'on'); ylabel(ax, yl{m});
    if m == 1, legend(ax, h, pernas, 'Location', 'eastoutside'); end
    if m == 3, ylim(ax, [-1.5 1.5]); xlabel(ax, 't [s]'); end
end
salvar(f, pasta, 'stewart-pernas-matlab.png', 17, 16);

% pose desejada x cinematica direta
f = nova();
ax = subplot(2,1,1); hold(ax, 'on'); h = [];
for i = 1:3, h(i) = plot(ax, t, r.Xcd(i,:), 'Color', cl(i,:)); end
hd = plot(ax, t, Xr(1:3,:), 'k--', 'LineWidth', 0.9);
grid(ax, 'on'); ylabel(ax, 'posição [m]'); legend(ax, [h(:); hd(1)], {'x','y','z','desejado'}, 'Location', 'eastoutside');
ax = subplot(2,1,2); hold(ax, 'on');
for i = 4:6, h(i-3) = plot(ax, t, rad2deg(r.Xcd(i,:)), 'Color', cl(i-3,:)); end
hd = plot(ax, t, rad2deg(Xr(4:6,:)), 'k--', 'LineWidth', 0.9);
grid(ax, 'on'); ylabel(ax, 'ângulos [graus]'); xlabel(ax, 't [s]');
legend(ax, [h(:); hd(1)], {'\phi','\theta','\psi','desejado'}, 'Location', 'eastoutside');
salvar(f, pasta, 'stewart-pose-matlab.png', 17, 11);

% erro
f = nova();
eX = Xr - r.X; eX(4:6,:) = atan2(sin(eX(4:6,:)), cos(eX(4:6,:)));
ax = subplot(2,1,1); hold(ax, 'on'); h = plot(ax, t, 1e3*eX(1:3,:));
plot(ax, par.ctrl.ts*[1 1], [-0.5 4.5], 'b--'); text(ax, par.ctrl.ts + 0.01, 3.5, 't_s = 0,25 s');
grid(ax, 'on'); xlim(ax, [0 1]); ylim(ax, [-0.5 4.5]);
ylabel(ax, 'erro de posição [mm]'); xlabel(ax, 't [s]'); legend(ax, h, {'x','y','z'}, 'Location', 'eastoutside');
ax = subplot(2,1,2); hold(ax, 'on');
for j = 1:3
    rj = A(j).res; tj = rj.t(:).';
    plot(ax, tj, max(abs(ref(A(j).tr, A(j).tr.L, tj) - rj.L), [], 1) + 1e-16, 'Color', cs(j,:));
end
set(ax, 'YScale', 'log', 'YTick', 10.^(-12:2:-2)); grid(ax, 'on'); ylim(ax, [1e-12 1e-2]);
ylabel(ax, 'max |L_{ref} - L| [m]'); xlabel(ax, 't [s]'); legend(ax, tits, 'Location', 'eastoutside');
salvar(f, pasta, 'stewart-erro-matlab.png', 17, 11);

% forcas
f = nova();
ax = subplot(2,1,1); hold(ax, 'on'); h = [];
for i = 1:6, h(i) = plot(ax, t, r.F(i,:), 'Color', cl(i,:)); end
plot(ax, t, r.Fcalc, 'k--', 'LineWidth', 0.9);
grid(ax, 'on'); ylabel(ax, 'F_i [N]'); legend(ax, h, pernas, 'Location', 'eastoutside');
ax = subplot(2,1,2);
semilogy(ax, t, max(abs(r.F - r.Fcalc), [], 1) + 1e-12, 'k'); grid(ax, 'on');
ylim(ax, [1e-10 1e2]); set(ax, 'YTick', 10.^(-10:2:2));
ylabel(ax, 'max |F - F_{calc}| [N]'); xlabel(ax, 't [s]'); legend(ax, 'diferença', 'Location', 'eastoutside');
salvar(f, pasta, 'stewart-forcas-matlab.png', 17, 11);

% termos
f = nova(); nomes = {'inercial','centrifugo','coriolis','gravitacional'};
tt = {'Inercial','Centrífugo','Coriolis','Gravitacional'};
for j = 1:4
    ax = subplot(2,2,j); hold(ax, 'on');
    for i = 1:6, plot(ax, t, r.termos.(nomes{j})(i,:), 'Color', cl(i,:)); end
    grid(ax, 'on'); title(ax, tt{j}); ylabel(ax, '[N]'); if j > 2, xlabel(ax, 't [s]'); end
end
salvar(f, pasta, 'stewart-termos-matlab.png', 17, 12);

% lambda e residuos das restricoes
f = nova();
ax = subplot(2,1,1); hold(ax, 'on');
for i = 1:6, plot(ax, t, r.lambda(i,:), 'Color', cl(i,:)); end
grid(ax, 'on'); ylabel(ax, '\lambda_i [N]'); legend(ax, {'1','2','3','4','5','6'}, 'Location', 'eastoutside');
ax = subplot(2,1,2);
semilogy(ax, t, max(abs(r.Phi),[],1) + 1e-18, 'k', t, max(abs(r.rv),[],1) + 1e-18, 'b', ...
    t, max(abs(r.ra),[],1) + 1e-18, 'r'); grid(ax, 'on'); ylim(ax, [1e-19 1e-8]); set(ax, 'YTick', 10.^(-18:3:-9));
xlabel(ax, 't [s]'); ylabel(ax, 'resíduo');
legend(ax, {'|\Phi| [m]', '|J_\Phi dq/dt| [m/s]', '|J_\Phi d^2q/dt^2 + dJ_\Phi/dt dq/dt| [m/s^2]'}, 'Location', 'eastoutside');
salvar(f, pasta, 'stewart-lambda-phi-matlab.png', 17, 11);

% singularidade
f = nova();
ax1 = subplot(2,1,1); hold(ax1, 'on'); ax2 = subplot(2,1,2); hold(ax2, 'on');
for j = 1:3
    rj = A(j).res; tj = rj.t(:).';
    plot(ax1, tj, rj.sing(1,:), 'Color', cs(j,:)); plot(ax2, tj, rj.sing(3,:), 'Color', cs(j,:));
end
grid(ax1, 'on'); grid(ax2, 'on'); ylim(ax1, [0 0.8]); ylim(ax2, [0.9 1.005]);
ylabel(ax1, '\sigma_{min}(A)'); ylabel(ax2, 'cos \theta'); xlabel(ax2, 't [s]');
legend(ax1, tits, 'Location', 'eastoutside'); legend(ax2, tits, 'Location', 'eastoutside');
salvar(f, pasta, 'stewart-singularidade-matlab.png', 17, 11);

% carga desconhecida
k = find([S.carga] > 0, 1);
if ~isempty(k)
    f = nova(); rc = S(k).res; tc = rc.t(:).'; ax = axes(f); hold(ax, 'on');
    plot(ax, t, 1e3*(Xr(3,:) - r.X(3,:)), 'k');
    plot(ax, tc, 1e3*(ref(S(k).tr, S(k).tr.X(3,:), tc) - rc.X(3,:)), 'r');
    grid(ax, 'on'); xlabel(ax, 't [s]'); ylabel(ax, 'erro em z [mm]');
    legend(ax, {'sem carga', sprintf('carga de %.1f kg desconhecida', S(k).carga)}, 'Location', 'northeast');
    salvar(f, pasta, 'stewart-carga-matlab.png', 16, 7.5);
end

% forca da perna 1 nas quatro leis (bloco Dinamica Inversa do Simulink)
f = nova(); ax = axes(f); hold(ax, 'on');
leis = {'cúbica','quíntica','sétima ordem','parábola–reta–parábola'}; h = []; nm = {};
for lei = 1:4
    k = find(strcmp({S.sup}, 'plano') & [S.carga] == 0 & [S.lei] == lei, 1);
    if isempty(k), continue; end
    h(end+1) = plot(ax, S(k).res.t, S(k).res.Fcalc(1,:), 'Color', cs(lei,:)); %#ok<AGROW>
    nm{end+1} = leis{lei}; %#ok<AGROW>
end
grid(ax, 'on'); xlabel(ax, 't [s]'); ylabel(ax, 'F_1 [N]'); legend(ax, h, nm, 'Location', 'eastoutside');
salvar(f, pasta, 'stewart-leis-forca-matlab.png', 17, 8);
end

%% ======================================================================
function resumo(S)
% numeros para comparar com as tabelas do relatorio (Octave)
fprintf('\n%-10s %5s %4s | %9s %9s %9s %9s | %7s %6s %7s\n', 'superficie', 'carga', 'lei', ...
    'errL t>1', 'max|Phi|', 'dF t>0.6', 'erro z fim', 'sig_min', 'cond', 'cos th');
for k = 1:numel(S)
    r = S(k).res; tr = S(k).tr; t = r.t(:).';
    Lr = interp1(tr.t(:), tr.L.', t(:), 'linear', 'extrap').';
    zr = interp1(tr.t(:), tr.X(3,:).', t(:), 'linear', 'extrap').';
    a = t > 1; b = t > 0.6;
    fprintf('%-10s %5.1f %4d | %9.2e %9.2e %9.2e %8.2fmm | %7.3f %6.2f %7.3f\n', S(k).sup, S(k).carga, S(k).lei, ...
        max(max(abs(Lr(:,a) - r.L(:,a)))), max(abs(r.Phi(:))), max(max(abs(r.F(:,b) - r.Fcalc(:,b)))), ...
        1e3*(zr(end) - r.X(3,end)), min(r.sing(1,:)), max(r.sing(2,:)), min(r.sing(3,:)));
end
r = S(1).res; nomes = fieldnames(r.termos);
fprintf('\nPicos dos termos no plano (quintica):');
for j = 1:numel(nomes), fprintf(' %s %.3f N;', nomes{j}, max(abs(r.termos.(nomes{j})(:)))); end
fprintf('\nValores do relatorio (Octave): errL 1,2e-10 / 1,2e-10 / 1,6e-10 m; erro z com carga 1,27 mm;\n');
fprintf('  sigma_min 0,432 / 0,395 / 0,420; cond 5,26 / 5,72 / 5,33; cos theta 0,978 / 0,977 / 0,956;\n');
fprintf('  termos no plano: grav 36,77; inercial 6,856; centrifugo 0,295; Coriolis 0,103 N.\n');
end

function f = nova()
f = figure('Visible', 'off', 'Color', 'w');
try, theme(f, 'light'); catch, end      % MATLAB em modo escuro: graficos com fundo branco
set(f, 'DefaultAxesFontSize', 10, 'DefaultLineLineWidth', 1.2);
end

function salvar(f, pasta, nome, w, h)
set(f, 'Units', 'centimeters', 'Position', [2 2 w h], ...
    'PaperUnits', 'centimeters', 'PaperPosition', [0 0 w h], 'PaperSize', [w h]);
arq = fullfile(pasta, nome);
if exist('exportgraphics', 'file')
    exportgraphics(f, arq, 'Resolution', 220);
else
    print(f, arq, '-dpng', '-r220');
end
d = dir(arq);
if isempty(d) || d.bytes == 0                % confere se o PNG foi mesmo gravado
    print(f, arq, '-dpng', '-r220'); d = dir(arq);
end
close(f); fprintf('figura %s (%.0f kB)\n', arq, d.bytes/1024);
end
