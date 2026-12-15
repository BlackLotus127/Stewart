function [Phi, Jphi, Jphid_qd, Phid] = bl_restricoes(q, qd, par)
% 6 restricoes de fechamento (uma por perna), como no quadro (equacao de fechamento direta):
%   Phi_i = ||s_i|| - L_i = 0 ,  s_i = p + R*P_i - B_i ,  u_i = s_i/||s_i||
%   Phi_d = Jphi*q_d ,  Jphi(i,:) = [ u_i' , (r_i x u_i)'*E , -e_i' ]   ->  Jphi = [Gs , -I6]  (6 x 12)
%   Jphi_d*q_d (i) = u_i'*((E_d*eta_d) x r_i + w x (w x r_i)) + v_i'*(I - u_i*u_i')*v_i/||s_i||
%   com v_i = p_d + w x r_i  (velocidade da ancoragem no disco)
p = q(1:3); L = q(7:12);
pd = qd(1:3); etad = qd(4:6);
[R, E, ~, dE_dth, dE_dpsi] = bl_rotacao(q(4:6));
w  = E*etad;
Ed = dE_dth*etad(2) + dE_dpsi*etad(3);
a_rot = Ed*etad;
Phi = zeros(6,1); Jphi = [zeros(6,6), -eye(6)]; Jphid_qd = zeros(6,1);
for i = 1:6
    r  = R*par.P(:,i);
    s  = p + r - par.B(:,i);
    ls = sqrt(s.'*s);
    u  = s/ls;
    Phi(i) = ls - L(i);
    Jphi(i,1:3) = u.';
    Jphi(i,4:6) = cross(r, u).'*E;
    v = pd + cross(w, r);
    Jphid_qd(i) = u.'*(cross(a_rot, r) + cross(w, cross(w, r))) + (v.'*v - (u.'*v)^2)/ls;
end
Phid = Jphi*qd;
end
