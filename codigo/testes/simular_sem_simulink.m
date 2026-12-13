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
y = [X0; bl_ci(X0, zeros(6,1), zeros(6,1), par); zeros(12,1)];

z = zeros(6,N);
res.t = t; res.q = zeros(12,N); res.qd = res.q; res.qdd = res.q;
res.F = z; res.lambda = z; res.Lref = z; res.Phi = z; res.Fcalc = z; res.Xcd = z; res.Xref = z;
nomes = {'inercial','centrifugo','coriolis','atrito','gravitacional'};
for j = 1:numel(nomes), res.termos.(nomes{j}) = z; end

for k = 1:N
    [dy, F, lam, Lr, X, dX, ddX] = passo(t(k), y, par);
    q = y(1:12); dq = y(13:24); ddq = dy(13:24);
    res.q(:,k) = q; res.qd(:,k) = dq; res.qdd(:,k) = ddq;
    res.F(:,k) = F; res.lambda(:,k) = lam; res.Lref(:,k) = Lr; res.Xref(:,k) = X;
    res.Phi(:,k)   = bloco_restricoes(q, dq, par);
    res.Fcalc(:,k) = bloco_dinamica_inversa(X, dX, ddX, par);
    res.Xcd(:,k)   = bloco_cinematica_direta(q(7:12), par);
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
[Lr, dLr, ddLr] = bloco_cinematica_inversa(X, dX, ddX, par);
q = y(1:12); dq = y(13:24);
F = bloco_controlador(Lr, dLr, ddLr, q, dq, par);
[ddq, lam] = bloco_dinamica_EL(F, q, dq, par);
dy = [dq; ddq];
end
