function [ddq, lambda] = bloco_dinamica_EL(F, q, dq, par)
% DINAMICA DIRETA - Euler-Lagrange com multiplicadores (sistema do quadro):
%   [ M     Jphi' ] [ q_dd   ]   [ tau - H1 - H2 - D - G            ]
%   [ Jphi  0     ] [ lambda ] = [ -Jphi_d*q_d - 2a*Phi_d - b^2*Phi ]
%   tau = [0_6 ; F]  (atuadores agem so em L_i);  a, b: Baumgarte
q = q(:); dq = dq(:);
[M, H1, H2, D, G] = bl_modelo(q, dq, par, 1);
[Phi, Jphi, Jphid_qd, Phid] = bl_restricoes(q, dq, par);
tau = [zeros(6,1); F(:)];
A = [M, Jphi.'; Jphi, zeros(6,6)];
b = [tau - H1 - H2 - D - G;
     -Jphid_qd - 2*par.baum_alfa*Phid - par.baum_beta^2*Phi];
x = A\b;
ddq = x(1:12);
lambda = x(13:18);
end
