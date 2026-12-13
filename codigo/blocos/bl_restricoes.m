function [Phi, Jphi, Jphid_qd, Phid] = bl_restricoes(q, qd, par)
% 6 restricoes de fechamento (uma por perna):
%   Phi_i = 1/2*(s_i'*s_i - L_i^2) = 0 ,  s_i = p + R*P_i - B_i
%   Jphi(i,:) = [ s_i' , (r_i x s_i)'*E , -L_i*e_i' ]          (6 x 12)
%   Jphi_d*q_d (i) = s_i_d'*s_i_d + s_i'*((E_d*eta_d) x r_i + omega x (omega x r_i)) - L_i_d^2
p = q(1:3); L = q(7:12);
pd = qd(1:3); etad = qd(4:6); Ld = qd(7:12);
[R, E, ~, dE_dth, dE_dpsi] = bl_rotacao(q(4:6));
w  = E*etad;
Ed = dE_dth*etad(2) + dE_dpsi*etad(3);
a_rot = Ed*etad;
Phi = zeros(6,1); Jphi = zeros(6,12); Jphid_qd = zeros(6,1);
for i = 1:6
    r  = R*par.P(:,i);
    s  = p + r - par.B(:,i);
    Phi(i) = 0.5*(s.'*s - L(i)^2);
    Jphi(i,1:3) = s.';
    Jphi(i,4:6) = cross(r, s).'*E;
    Jphi(i,6+i) = -L(i);
    sd = pd + cross(w, r);
    Jphid_qd(i) = sd.'*sd + s.'*(cross(a_rot, r) + cross(w, cross(w, r))) - Ld(i)^2;
end
Phid = Jphi*qd;
end
