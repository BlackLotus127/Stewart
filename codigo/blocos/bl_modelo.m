function [M, H1, H2, D, G] = bl_modelo(q, qd, par, fm)
% Termos de Euler-Lagrange (Cap. 4).  fm = fator de massa (1 = modelo exato)
%   Ec = 1/2*q_d'*M*q_d ,  M = blkdiag(mp*I3, Eb'*Ip*Eb, ma*I6)
%   Ep = -mp*g'*p ,  Ed = 1/2*mu*sum(L_i_d^2)
%   H1_i = sum_j c_ijj*q_dj^2 (centrifugo) ; H2_i = sum_{j~=k} c_ijk*q_dj*q_dk (Coriolis)
%   c_ijk = 1/2*(dM_ij/dq_k + dM_ik/dq_j - dM_jk/dq_i) ;  D = dEd/dq_d ;  G = dEp/dq
mp = par.mp*fm; Ip = par.Ip*fm; ma = par.ma*fm;
etad = qd(4:6);
[~, ~, Eb, ~, ~, dEb_dphi, dEb_dth] = bl_rotacao(q(4:6));
M = zeros(12,12);
M(1:3,1:3)   = mp*eye(3);
M(4:6,4:6)   = Eb.'*Ip*Eb;
M(7:12,7:12) = ma*eye(6);
dMr = zeros(3,3,3);                          % d(M_rot)/d(phi, theta, psi)
dMr(:,:,1) = dEb_dphi.'*Ip*Eb + Eb.'*Ip*dEb_dphi;
dMr(:,:,2) = dEb_dth.'*Ip*Eb  + Eb.'*Ip*dEb_dth;
H1r = zeros(3,1); H2r = zeros(3,1);
for a = 1:3
    for b = 1:3
        for c = 1:3
            cabc = 0.5*(dMr(a,b,c) + dMr(a,c,b) - dMr(b,c,a));
            if b == c
                H1r(a) = H1r(a) + cabc*etad(b)^2;
            else
                H2r(a) = H2r(a) + cabc*etad(b)*etad(c);
            end
        end
    end
end
H1 = [zeros(3,1); H1r; zeros(6,1)];
H2 = [zeros(3,1); H2r; zeros(6,1)];
D  = [zeros(6,1); par.mu*qd(7:12)];
G  = [-mp*par.g; zeros(9,1)];
end
