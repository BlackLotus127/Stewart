function [X, dX, ddX] = bloco_planejamento(t, par)
% PLANEJAMENTO DE TRAJETORIA (Cap. 5), calculado dentro do Simulink a cada t.
% Lei temporal: polinomio de 5a ordem s(t) com repouso nos extremos,
% precedido e seguido de uma espera parada. Pose do disco X(s) sobre a
% superficie (bl_pose_superficie) e derivadas pela regra da cadeia:
%   X_d = X'(s)*s_d ,  X_dd = X''(s)*s_d^2 + X'(s)*s_dd
% X'(s) e X''(s) por diferencas finitas em s (h = 1e-4).
%
% ---------------- TEORIA E METODO USADOS ----------------
% TEORIA : planejamento de trajetoria (Cap. 5): polinomio de 5a ordem no
%          tempo (posicao, velocidade e aceleracao nulas nos extremos) aplicado
%          ao parametro do caminho; pose pelo referencial da ferramenta.
% METODO : regra da cadeia; X'(s) e X''(s) por diferencas finitas centrais.
% POR QUE 5a ORDEM: 6 condicoes (s, s_d, s_dd = 0 em tau=0; s=1, s_d=s_dd=0 em
%   tau=1) -> 6 coeficientes. a0=a1=a2=0 e [1 1 1; 3 4 5; 6 12 20]*[a3;a4;a5]
%   = [1;0;0] -> a3=10, a4=-15, a5=6. A 3a ordem nao zera s_dd nas pontas
%   (salto de 6/T^2 -> degrau de forca no torque calculado).
% ---------------------------------------------------------
tp = par.traj;
tau = min(max((t - tp.espera)/tp.T, 0), 1);
s   = 10*tau^3 - 15*tau^4 + 6*tau^5;
sd  = (30*tau^2 - 60*tau^3 + 30*tau^4)/tp.T;
sdd = (60*tau - 180*tau^2 + 120*tau^3)/tp.T^2;
if t < tp.espera || t > tp.espera + tp.T
    sd = 0; sdd = 0;
end
h = 1e-4;
X = bl_pose_superficie(s, par);
if s > h && s < 1 - h
    dp = rel(bl_pose_superficie(s + h, par), X);
    dm = rel(bl_pose_superficie(s - h, par), X);
    d1 = (dp - dm)/(2*h);
    d2 = (dp + dm)/h^2;
elseif s <= h
    d1p = rel(bl_pose_superficie(s + h, par), X);
    d2p = rel(bl_pose_superficie(s + 2*h, par), X);
    d3p = rel(bl_pose_superficie(s + 3*h, par), X);
    d1 = (4*d1p - d2p)/(2*h);
    d2 = (-5*d1p + 4*d2p - d3p)/h^2;
else
    d1m = rel(bl_pose_superficie(s - h, par), X);
    d2m = rel(bl_pose_superficie(s - 2*h, par), X);
    d3m = rel(bl_pose_superficie(s - 3*h, par), X);
    d1 = (-4*d1m + d2m)/(2*h);
    d2 = (-5*d1m + 4*d2m - d3m)/h^2;
end
dX  = d1*sd;
ddX = d2*sd^2 + d1*sdd;
end

function d = rel(Xa, Xb)
% diferenca Xa - Xb com os angulos de Euler reduzidos a (-pi, pi]
d = Xa - Xb;
for k = 4:6
    d(k) = atan2(sin(d(k)), cos(d(k)));
end
end
