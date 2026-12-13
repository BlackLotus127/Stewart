function m = stewart_modelo_dinamico(q, qd, par, fator_massa)
% STEWART_MODELO_DINAMICO  Termos de Euler-Lagrange da Stewart (Cap. 4).
%
% Corpos ("figuras simples", v2 p.1):
%   corpo 0 : base fixa
%   corpo 7 : disco superior (cilindro, massa mp, inercia Ip no CM)
%   corpos 1..6 : haste movel de cada atuador, massa equivalente ma que
%                 so translada ao longo da perna (L_i_d).
%
% Energia cinetica:
%   Ec = 1/2*mp*p_d'*p_d + 1/2*w_b'*Ip*w_b + sum 1/2*ma*L_i_d^2
%        w_b = Eb(eta)*eta_d  (velocidade angular em {P})
%      = 1/2*q_d'*M(q)*q_d ,  M = blkdiag( mp*I3 , Eb'*Ip*Eb , ma*I6 )
% Energia potencial (gravidade):   Ep = -mp*g'*p
% Funcao de dissipacao (quadro):   Ed = 1/2*mu*sum L_i_d^2
%
% Equacao de movimento (quadro do professor):
%   Qext + tau = M*q_dd + H1 + H2 + D + G + Jphi'*lambda
%   H1 : centrifugo  (termos em q_dj^2)        H1_i = sum_j c_ijj*q_dj^2
%   H2 : Coriolis    (termos em q_dj*q_dk,j~=k) H2_i = sum_{j~=k} c_ijk*q_dj*q_dk
%   c_ijk = 1/2*(dM_ij/dq_k + dM_ik/dq_j - dM_jk/dq_i)   (Christoffel)
%   D = dEd/dq_d ,  G = dEp/dq
%
% fator_massa (opcional) escala mp, Ip e ma -> erro de modelo no controle.
if nargin < 4, fator_massa = 1; end
q = q(:); qd = qd(:);
mp = par.mp*fator_massa; Ip = par.Ip*fator_massa; ma = par.ma*fator_massa;
eta = q(4:6); etad = qd(4:6);
[~, ~, Eb, ~, ~, dEb_dphi, dEb_dth] = stewart_rotacao(eta);

Mr = Eb.'*Ip*Eb;
M = zeros(12);
M(1:3,1:3)   = mp*eye(3);
M(4:6,4:6)   = Mr;
M(7:12,7:12) = ma*eye(6);

% derivadas da matriz de massa rotacional em relacao a phi, theta, psi
dMr = zeros(3,3,3);
dMr(:,:,1) = dEb_dphi.'*Ip*Eb + Eb.'*Ip*dEb_dphi;
dMr(:,:,2) = dEb_dth.'*Ip*Eb  + Eb.'*Ip*dEb_dth;
% dMr(:,:,3) = 0  (nao depende de psi)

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
m.M  = M;
m.H1 = [zeros(3,1); H1r; zeros(6,1)];
m.H2 = [zeros(3,1); H2r; zeros(6,1)];
m.D  = [zeros(6,1); par.mu*qd(7:12)];
m.G  = [-mp*par.g; zeros(3,1); zeros(6,1)];
m.Ec = 0.5*qd.'*M*qd;
m.Ep = -mp*par.g.'*q(1:3);
end
