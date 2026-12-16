function [X, dX, ddX] = bloco_planejamento(t, par)
% PLANEJAMENTO DE TRAJETORIA (Cap. 5), calculado dentro do Simulink a cada t.
% Lei temporal s(t) escolhida em par.traj.lei (bl_lei_temporal): cubica,
% quintica (padrao), 7a ordem ou parabola-reta-parabola, com espera parada
% antes e depois. Pose do disco X(s) sobre a superficie (bl_pose_superficie)
% e derivadas no tempo pela regra da cadeia, com as derivadas ANALITICAS em s:
%   p_d  = p_u*s_d ,               p_dd = p_uu*s_d^2 + p_u*s_dd
%   w    = w_u*s_d ,               w_d  = w_uu*s_d^2 + w_u*s_dd    ([w]x = R_d*R^T)
%   eta_d = E^-1*w ,               eta_dd = E^-1*(w_d - E_d*eta_d)
%
% ---------------- TEORIA E METODO USADOS ----------------
% TEORIA : planejamento de trajetoria (Cap. 5; PDF 7.4; quadro 16/09): lei de
%          movimento s(t) aplicada ao parametro do caminho; pose pelo
%          referencial da ferramenta (PDF 2.2); omega pela derivada de R(t)
%          (PDF 7.4) e eta_d = E^-1*omega (Cap. 3).
% METODO : regra da cadeia com derivadas analiticas (sem diferencas finitas).
% POR QUE 5a ORDEM (padrao): 6 condicoes (s, s', s'' nas duas pontas) -> 6
%   coeficientes. a0=a1=a2=0 e [1 1 1; 3 4 5; 6 12 20]*[a3;a4;a5] = [1;0;0]
%   -> a3=10, a4=-15, a5=6. A cubica e a parabola-reta-parabola nao zeram s''
%   (saltos de aceleracao -> degraus de forca no torque calculado).
% ---------------------------------------------------------
[s, sd, sdd] = bl_lei_temporal(t, par.traj);
[X, ~, ~, p_u, p_uu, w_u, w_uu] = bl_pose_superficie(s, par);
w  = w_u*sd;
wd = w_uu*sd^2 + w_u*sdd;
[~, E, ~, dE_dth, dE_dpsi] = bl_rotacao(X(4:6));
etad = E \ w;
Ed = dE_dth*etad(2) + dE_dpsi*etad(3);
dX  = [p_u*sd; etad];
ddX = [p_uu*sd^2 + p_u*sdd; E \ (wd - Ed*etad)];
end
