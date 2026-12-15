function [M, H1, H2, G, Ep] = bl_modelo(q, qd, par, fm)
% Termos de Euler-Lagrange (Cap. 4) com o disco E as pernas.  fm = fator de
% massa (1 = modelo exato; o controlador pode usar outro valor).
%
% Corpos (figuras simples):
%   disco   : cilindro macico, massa mp, inercia Ip no CM (eixos {P})
%   perna i : cilindro (mc, CM a kc da junta U) e haste (mh, CM a L_i - kh
%             da junta U), ambos barras finas alinhadas com u_i = s_i/|s_i|,
%             que giram com a perna (inercia transversal Ic, Ih; giro em
%             torno do proprio eixo desprezado). A haste tambem desliza (L_i).
% Velocidades (s_i = p + R*P_i - B_i, r_i = R*P_i, X = [p; eta]):
%   s_i_d = Gs_i*X_d ,  Gs_i = [I3, -[r_i]x*E]
%   u_i_d = A_i*X_d ,   A_i  = (I - u_i*u_i')/|s_i| * Gs_i
%   v_cil = kc*A_i*X_d ;  v_haste = (L_i - kh)*A_i*X_d + u_i*L_i_d ;  omega_perna = u_i x u_i_d
% Energia cinetica  Ec = 1/2*q_d'*M*q_d :
%   M_XX = blkdiag(mp*I3, Eb'*Ip*Eb) + sum_i k_i*A_i'*A_i ,
%          k_i = mc*kc^2 + Ic + mh*(L_i - kh)^2 + Ih
%   M_LL = mh*I6 ,  M_XL = 0  (pois u_i'*A_i = 0)
% Energia potencial  Ep = -g'*(mp*p + sum_i [mc*c_cil + mh*c_haste])
%   H1_i = sum_j D_ijj*q_dj^2 (centrifugo) ; H2_i = sum_{j<k} 2*D_ijk*q_dj*q_dk (Coriolis)
%   D_ijk = 1/2*(dM_ij/dq_k + dM_ik/dq_j - dM_jk/dq_i) ;  G = dEp/dq
%
% ---------------- TEORIA E METODO USADOS ----------------
% TEORIA : formulacao de Euler-Lagrange (Cap. 4; quadro 11/11; PDF 5.5):
%          Ec = soma de 1/2*m*v_cm'*v_cm + 1/2*w'*I*w de cada corpo, com
%          v_cm = J_L*q_d e w = J_A*q_d (jacobianos de cada corpo, como no
%          quadro) -> M(q) = soma(m*J_L'*J_L + J_A'*I*J_A).
%          Ep = -soma(m*g'*p_cm) -> G = dEp/dq.
%          Termos de velocidade com os coeficientes de Christoffel D_ijk
%          (Cap. 4): H1 = centrifugo (q_dj^2), H2 = Coriolis (q_dj*q_dk, j<k).
% METODO : expressoes fechadas para M, G e para as derivadas dM/dq_k;
%          D_ijk somados na forma compacta (mesmo resultado). Sem atrito.
% ---------------------------------------------------------
mp = par.mp*fm; Ip = par.Ip*fm;
mc = par.mc*fm; Ic = par.Ic*fm; mh = par.ma*fm; Ih = par.Ih*fm;
kc = par.kc; kh = par.kh; g = par.g;
p = q(1:3); L = q(7:12);
[R, E, Eb, dE_dth, dE_dpsi, dEb_dphi, dEb_dth] = bl_rotacao(q(4:6));

M  = zeros(12,12);
dM = zeros(12,12,12);                 % dM(:,:,k) = dM/dq_k
M(1:3,1:3) = mp*eye(3);
M(4:6,4:6) = Eb.'*Ip*Eb;
dM(4:6,4:6,4) = dEb_dphi.'*Ip*Eb + Eb.'*Ip*dEb_dphi;
dM(4:6,4:6,5) = dEb_dth.'*Ip*Eb  + Eb.'*Ip*dEb_dth;
M(7:12,7:12) = mh*eye(6);
G  = [-mp*g; zeros(9,1)];
Ep = -mp*(g.'*p);

for i = 1:6
    r  = R*par.P(:,i);
    s  = p + r - par.B(:,i);
    ls = sqrt(s.'*s);
    u  = s/ls;
    Pu = eye(3) - u*u.';
    Gs = [eye(3), -cruz(r)*E];
    A  = Pu*Gs/ls;
    ki = mc*kc^2 + Ic + mh*(L(i) - kh)^2 + Ih;
    AA = A.'*A;
    M(1:6,1:6) = M(1:6,1:6) + ki*AA;
    % derivadas de A em relacao a X (analiticas)
    for k = 1:6
        gk = Gs(:,k);                 % ds/dX_k
        dGs = zeros(3,6);
        if k >= 4
            Ek = E(:,k-3);            % dr/deta = (E e_k) x r
            dr = cruz(Ek)*r;
            dE = zeros(3,3);
            if k == 5, dE = dE_dth; elseif k == 6, dE = dE_dpsi; end
            dGs(:,4:6) = -cruz(dr)*E - cruz(r)*dE;
        end
        dls = u.'*gk;
        du  = Pu*gk/ls;
        dA  = -dls/ls*A + (-(du*u.' + u*du.')*Gs + Pu*dGs)/ls;
        dM(1:6,1:6,k) = dM(1:6,1:6,k) + ki*(dA.'*A + A.'*dA);
    end
    dM(1:6,1:6,6+i) = 2*mh*(L(i) - kh)*AA;
    % gravidade das pernas
    w = mc*kc + mh*(L(i) - kh);
    G(1:6) = G(1:6) - w*(A.'*g);
    G(6+i) = -mh*(g.'*u);
    Ep = Ep - (mc + mh)*(g.'*par.B(:,i)) - w*(g.'*u);
end

% Soma com D_ijk em forma compacta (mesmo resultado de sum_jk D_ijk*q_dj*q_dk):
%   sum_jk D_ijk*q_dj*q_dk = (M_d*q_d)_i - 1/2*q_d'*(dM/dq_i)*q_d ,  M_d = sum_k dM/dq_k*q_dk
%   parte j = k (centrifugo): H1_i = sum_j [dM_ij/dq_j - 1/2*dM_jj/dq_i]*q_dj^2
Md = zeros(12,12); Hq = zeros(12,1); H1 = zeros(12,1);
for k = 1:12
    Dk = dM(:,:,k);
    Md = Md + Dk*qd(k);
    Hq(k) = qd.'*Dk*qd;
    H1 = H1 + Dk(:,k)*qd(k)^2;
    H1(k) = H1(k) - 0.5*(diag(Dk).'*(qd.^2));
end
H2 = Md*qd - 0.5*Hq - H1;
end

function S = cruz(v)
% matriz antissimetrica: cruz(v)*w = v x w
S = [0, -v(3), v(2); v(3), 0, -v(1); -v(2), v(1), 0];
end
