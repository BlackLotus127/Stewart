function [ddq, lambda] = bloco_dinamica_EL(F, q, dq, par)
% DINAMICA DIRETA - Euler-Lagrange com multiplicadores (sistema do quadro, A x = b):
%   [ M     Jphi' ] [ q_dd   ]   [ tau - H1 - H2 - G ]
%   [ Jphi  0     ] [ lambda ] = [ -Jphi_d*q_d       ]
%   tau = [0_6 ; F]  (atuadores agem so em L_i)
q = q(:); dq = dq(:);
[M, H1, H2, G] = bl_modelo(q, dq, par, 1);
[~, Jphi, Jphid_qd] = bl_restricoes(q, dq, par);
tau = [zeros(6,1); F(:)];
A = [M, Jphi.'; Jphi, zeros(6,6)];
b = [tau - H1 - H2 - G;
     -Jphid_qd];
x = A\b;
ddq = x(1:12);
lambda = x(13:18);
end
