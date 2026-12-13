function res = stewart_simular(tr, par, opc)
% STEWART_SIMULAR  Mesma cadeia do modelo Simulink, em codigo MATLAB puro
% (Runge-Kutta 4 de passo fixo = solver ode4 do Simulink). Serve para
% conferir o Simulink e para rodar sem ele (ex.: GNU Octave).
%
%   Planejamento -> Cinematica Inversa -> Controlador -> Dinamica (EL+lambda)
%   -> Integrador (q_dd -> q_d) -> Integrador (q_d -> q)   [diagrama do quadro]
%
% opc.erro_inicial : desvio da pose inicial do disco (6x1) para mostrar a
%                    convergencia do controlador (padrao 4 mm em z).
if nargin < 3, opc = struct(); end
if ~isfield(opc, 'erro_inicial'), opc.erro_inicial = [0;0;-0.004;0;0;0]; end
if ~isfield(opc, 'dt'), opc.dt = tr.t(2) - tr.t(1); end
dt = opc.dt; t = (0:dt:tr.T).'; N = numel(t);

X0 = tr.X(:,1) + opc.erro_inicial;
q = stewart_estado_completo(X0, zeros(6,1), zeros(6,1), par);
qd = zeros(12,1);

res.t = t; res.q = zeros(12,N); res.qd = res.q; res.qdd = res.q;
res.F = zeros(6,N); res.lambda = res.F; res.Lref = res.F; res.Ldref = res.F;
res.Phi = zeros(6,N);
nomes = {'inercial','centrifugo','coriolis','atrito','gravitacional'};
for j = 1:numel(nomes), res.termos.(nomes{j}) = zeros(6,N); end

f = @(tt, y) derivada(tt, y, tr, par);
y = [q; qd];
for k = 1:N
    [dy, F, lam, Lr, Ldr] = f(t(k), y);
    res.q(:,k) = y(1:12); res.qd(:,k) = y(13:24); res.qdd(:,k) = dy(13:24);
    res.F(:,k) = F; res.lambda(:,k) = lam; res.Lref(:,k) = Lr; res.Ldref(:,k) = Ldr;
    res.Phi(:,k) = stewart_restricoes(y(1:12), y(13:24), par);
    [~, ~, tm] = stewart_dinamica_inversa(y(1:12), y(13:24), dy(13:24), par);
    for j = 1:numel(nomes), res.termos.(nomes{j})(:,k) = tm.(nomes{j}); end
    if k == N, break; end
    k1 = dy;
    k2 = f(t(k)+dt/2, y + dt/2*k1);
    k3 = f(t(k)+dt/2, y + dt/2*k2);
    k4 = f(t(k)+dt,   y + dt*k3);
    y = y + dt/6*(k1 + 2*k2 + 2*k3 + k4);
end
res.X = res.q(1:6,:); res.L = res.q(7:12,:);
end

function [dy, F, lam, Lr, Ldr] = derivada(tt, y, tr, par)
% 1) Planejamento (interpolacao da trajetoria desejada)
Xd   = interp_col(tr.t, tr.X,   tt);
dXd  = interp_col(tr.t, tr.Xd,  tt);
ddXd = interp_col(tr.t, tr.Xdd, tt);
% 2) Cinematica inversa
[Lr, Ldr, Lddr] = stewart_cinematica_inversa(Xd, dXd, ddXd, par);
% 3) Controlador
q = y(1:12); qd = y(13:24);
F = stewart_controlador(Lr, Ldr, Lddr, q, qd, par);
% 4) Dinamica direta (Euler-Lagrange + multiplicadores)
[qdd, lam] = stewart_dinamica_direta(q, qd, F, par);
% 5) Integradores
dy = [qd; qdd];
end

function v = interp_col(t, M, tt)
tt = min(max(tt, t(1)), t(end));
k = min(floor((tt - t(1))/(t(2) - t(1))) + 1, numel(t) - 1);
a = (tt - t(k))/(t(k+1) - t(k));
v = (1 - a)*M(:,k) + a*M(:,k+1);
end
