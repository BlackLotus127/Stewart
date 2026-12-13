function [Kp, Kd, wn, ts_obtido] = stewart_ganhos(ts, criterio, zeta)
% STEWART_GANHOS  Calculo AUTOMATICO dos ganhos (v2 p.3).
%
% Com torque calculado, o erro de cada perna obedece
%     e_dd + Kd*e_d + Kp*e = 0   ->   Kp = wn^2 ,  Kd = 2*zeta*wn
% Dado o tempo de assentamento ts e o criterio (0.02 = 2%, 0.05 = 5%),
% wn e calculado pela resposta ao degrau do 2a ordem: o tempo de
% assentamento escala com 1/wn, entao mede-se t_s para wn = 1 e
% wn = t_s(wn=1)/ts. Vale para zeta < 1, = 1 ou > 1.
% (Aproximacoes de livro: 2% -> wn = 4/(zeta*ts); 5% -> wn = 3/(zeta*ts).)
if nargin < 2 || isempty(criterio), criterio = 0.02; end
if nargin < 3 || isempty(zeta), zeta = 1; end
t = linspace(0, 60/max(zeta,0.05), 200001);
y = degrau_2a_ordem(t, zeta);              % wn = 1
fora = find(abs(y - 1) > criterio, 1, 'last');
ts1 = t(min(fora + 1, numel(t)));
wn = ts1/ts;
Kp = wn^2;
Kd = 2*zeta*wn;
ts_obtido = ts1/wn;
end

function y = degrau_2a_ordem(t, z)
if abs(z - 1) < 1e-9
    y = 1 - (1 + t).*exp(-t);
elseif z < 1
    wd = sqrt(1 - z^2);
    y = 1 - exp(-z*t).*(cos(wd*t) + z/wd*sin(wd*t));
else
    r = sqrt(z^2 - 1); s1 = -z + r; s2 = -z - r;
    y = 1 + (s2*exp(s1*t) - s1*exp(s2*t))/(s1 - s2);
end
end
