function [Phi, Jphi, Jphid_qd, Phid] = bl_restricoes(q, qd, par)
% 6 restricoes de fechamento (uma por perna), como no quadro (equacao de fechamento direta):
%   Phi_i = ||s_i|| - L_i = 0 ,  s_i = p + R*P_i - B_i ,  u_i = s_i/||s_i||
%   Phi_d = Jphi*q_d ,  Jphi(i,:) = [ u_i' , (r_i x u_i)'*E , -e_i' ]   ->  Jphi = [Gs , -I6]  (6 x 12)
%   Jphi_d*q_d (i) = u_i'*((E_d*eta_d) x r_i + w x (w x r_i)) + v_i'*(I - u_i*u_i')*v_i/||s_i||
%   com v_i = p_d + w x r_i  (velocidade da ancoragem no disco)
%
% ---------------- TEORIA E METODO USADOS ----------------
% TEORIA : restricoes holonomicas de cadeia fechada (quadro 09/11 e 11/11;
%          PDF 5.2-5.4): Phi(q) = 0 com q dependente (12 coord., 6 malhas
%          independentes -> 6 equacoes). Jacobiano das restricoes Jphi = dPhi/dq
%          e termo de velocidade Jphi_d*q_d da restricao em aceleracao
%          Jphi*q_dd = -Jphi_d*q_d (quadro).
%          Equivale aos 5 circuitos independentes (perna 1 com perna j):
%          Psi_j = B_1 + L_1 u_1 + R(P_j - P_1) - B_j - L_j u_j = Phi_j u_j - Phi_1 u_1,
%          j = 2..6, mais o fechamento da perna 1 (que fixa p). Os 2 angulos
%          de cada junta U sao eliminados pela norma: 12 - 6 = 21 - 15 = 6 GDL.
% METODO : derivacao analitica (regra da cadeia em ||s_i||); sem Baumgarte.
% ---------------------------------------------------------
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
