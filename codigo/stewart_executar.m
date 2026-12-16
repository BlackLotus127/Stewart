function [res, tr] = stewart_executar(superficie, par, usar_simulink)
% STEWART_EXECUTAR  Uma simulacao completa para uma superficie:
%   trajetoria -> (re)cria o modelo se preciso -> sim('stewart_EL') -> le os sinais
% Usado pelo app (app_stewart_dinamica).
%   superficie : 'plano' | 'elipsoide' | 'livre'
%   usar_simulink = false -> mesmas funcoes dos blocos sem Simulink (RK4, ex.: Octave)
%
% ---------------- TEORIA E METODO USADOS ----------------
% TEORIA : encadeia planejamento (Cap. 5) -> cinematica inversa (Cap. 3) ->
%          controle (PDF 7.1) -> dinamica direta EL (Cap. 4/quadro) ->
%          cinematica direta diferencial (Cap. 3), como no diagrama do quadro.
% METODO : sim('stewart_EL') (ode4, 1 ms) ou, sem Simulink, RK4 com as
%          mesmas funcoes dos blocos.
% ---------------------------------------------------------
if nargin < 3, usar_simulink = true; end
pasta = fileparts(mfilename('fullpath'));

tr = stewart_trajetoria(superficie, par);
if ~tr.dentro_dos_cursos || ~tr.juntas_ok
    error(['A trajetoria em "%s" sai do espaco de trabalho (cursos, angulos das juntas ' ...
           'passivas ou interferencia das pernas). Ajuste a superficie.'], superficie);
end
X0 = tr.X(:,1) + [0;0;-0.004;0;0;0];          % pequeno erro inicial (4 mm em z)
q0 = [X0; bl_ci(X0, zeros(6,1), zeros(6,1), par)];
qd0 = zeros(12,1);

if usar_simulink
    % do MATLAB vao so parametros constantes (par) e condicoes iniciais (q0, qd0)
    par.traj = tr.par_traj;
    assignin('base', 'par', par);
    assignin('base', 'q0', q0);
    assignin('base', 'qd0', qd0);
    stewart_preparar_modelo(false);      % usa o .slx existente
    out = sim('stewart_EL', 'StopTime', num2str(tr.T));
    res = stewart_ler_simulink(out);
else
    res = simular_sem_simulink(tr, par);
end
res.superficie = superficie;
end

%% ======================================================================
%% Leitura dos sinais do Simulink (antes stewart_ler_simulink.m)
%% ======================================================================
function res = stewart_ler_simulink(out)
% STEWART_LER_SIMULINK  Converte a saida do sim('stewart_EL') para o mesmo
% formato de simular_sem_simulink, abaixo (campos t, q, qd, qdd, X, L, F, ...).
v = @(nome) valores(out, nome);
[res.t, q] = v('sl_q');
[~, res.qd]     = v('sl_dq');
[~, res.qdd]    = v('sl_ddq');
[~, res.F]      = v('sl_F');
[~, res.Lref]   = v('sl_Lref');
[~, res.lambda] = v('sl_lambda');
[~, r]          = v('sl_Phi');            % residuos [Phi; Jphi*dq; Jphi*ddq + dJphi*dq]
res.Phi = r(1:6,:); res.rv = r(7:12,:); res.ra = r(13:18,:);
[~, res.Fcalc]  = v('sl_Fcalc');          % dinamica inversa (bloco)
[~, res.Xcd]    = v('sl_Xcd');            % cinematica direta (bloco)
[~, res.Xref]   = v('sl_Xref');
[~, T]          = v('sl_termos');           % 6 x 4 x N
[~, res.sing]   = v('sl_sing');             % [sigma_min; cond; cos(theta)] (PDF 6.3)
res.q = q; res.X = q(1:6,:); res.L = q(7:12,:);
nomes = {'inercial','centrifugo','coriolis','gravitacional'};
for j = 1:4, res.termos.(nomes{j}) = squeeze(T(:,j,:)); end
end

function [t, M] = valores(out, nome)
s = out.get(nome);
t = s.time(:);
M = s.signals.values;
if ndims(M) == 2
    M = M.';                                 % N x n -> n x N (sinal 1-D)
elseif size(M, 2) == 1
    M = reshape(M, size(M,1), []);           % n x 1 x N -> n x N (sinal 2-D coluna)
end                                          % 6 x 4 x N (termos) fica como esta
end

%% ======================================================================
%% Mesma malha sem Simulink (antes testes/simular_sem_simulink.m)
%% ======================================================================
function res = simular_sem_simulink(tr, par, opc)
% SIMULAR_SEM_SIMULINK  Executa as MESMAS funcoes dos blocos do Simulink
% (pasta blocos/), ligadas como no modelo stewart_EL, com Runge-Kutta 4 de
% passo fixo (= solver ode4). Nao ha nenhuma conta propria aqui: serve
% so para rodar sem Simulink (ex.: GNU Octave) e para os testes.
%
%   Planejamento -> Cinematica Inversa -> Controlador -> Dinamica EL
%   -> Integrador (q_dd -> q_d) -> Integrador (q_d -> q)
%   + Cinematica Direta, Dinamica Inversa (ref), Termos e Phi (registro)
if nargin < 3, opc = struct(); end
if ~isfield(opc, 'erro_inicial'), opc.erro_inicial = [0;0;-0.004;0;0;0]; end
if ~isfield(opc, 'dt'), opc.dt = 1e-3; end
par.traj = tr.par_traj;
dt = opc.dt; t = (0:dt:tr.T).'; N = numel(t);

X0 = bloco_planejamento(0, par) + opc.erro_inicial;
y = [X0; bl_ci(X0, zeros(6,1), zeros(6,1), par); zeros(12,1); X0];   % + estado da cin. direta

z = zeros(6,N);
res.t = t; res.q = zeros(12,N); res.qd = res.q; res.qdd = res.q;
res.F = z; res.lambda = z; res.Lref = z; res.Phi = z; res.rv = z; res.ra = z; res.Fcalc = z; res.Xcd = z; res.Xref = z; res.sing = zeros(3,N);
nomes = {'inercial','centrifugo','coriolis','gravitacional'};
for j = 1:numel(nomes), res.termos.(nomes{j}) = z; end

for k = 1:N
    [dy, F, lam, Lr, X, dX, ddX] = passo(t(k), y, par);
    q = y(1:12); dq = y(13:24); ddq = dy(13:24);
    res.q(:,k) = q; res.qd(:,k) = dq; res.qdd(:,k) = ddq;
    res.F(:,k) = F; res.lambda(:,k) = lam; res.Lref(:,k) = Lr; res.Xref(:,k) = X;
    r = bloco_restricoes(q, dq, ddq, par);
    res.Phi(:,k) = r(1:6); res.rv(:,k) = r(7:12); res.ra(:,k) = r(13:18);
    res.Fcalc(:,k) = bloco_dinamica_inversa(X, dX, ddX, par);
    res.Xcd(:,k)   = y(25:30);
    res.sing(:,k)  = bloco_singularidade(q, par);     % PDF 6.3
    T = bloco_termos(q, dq, ddq, par);
    for j = 1:numel(nomes), res.termos.(nomes{j})(:,k) = T(:,j); end
    if k == N, break; end
    k1 = dy;
    k2 = passo(t(k)+dt/2, y + dt/2*k1, par);
    k3 = passo(t(k)+dt/2, y + dt/2*k2, par);
    k4 = passo(t(k)+dt,   y + dt*k3, par);
    y = y + dt/6*(k1 + 2*k2 + 2*k3 + k4);
end
res.X = res.q(1:6,:); res.L = res.q(7:12,:);
end

function [dy, F, lam, Lr, X, dX, ddX] = passo(tt, y, par)
[X, dX, ddX] = bloco_planejamento(tt, par);
Lr = bloco_cinematica_inversa(X, dX, ddX, par);        % L_ref (graficos)
q = y(1:12); dq = y(13:24);
F = bloco_controlador(X, dX, ddX, q, dq, par);       % PD na pose (PDF 7.2)
[ddq, lam] = bloco_dinamica_EL(F, q, dq, par);
dXcd = bloco_cinematica_direta(y(25:30), dq, par);   % cin. direta diferencial
dy = [dq; ddq; dXcd];
end
