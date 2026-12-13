function [L, Ld, Ldd, J] = stewart_cinematica_inversa(X, Xd, Xdd, par)
% STEWART_CINEMATICA_INVERSA  Pose do disco -> comprimentos das pernas.
%
%   X   = [p; eta]        pose do disco (p em {0}, eta = Euler ZYX)
%   Xd  = [p_d; eta_d]    derivadas temporais
%   Xdd = [p_dd; eta_dd]
%
% Cap. 2 (posicao) - fechamento vetorial de cada perna i:
%   s_i = p + R*P_i - B_i ,   L_i = ||s_i||
% Cap. 3 (velocidade) - derivando L_i^2 = s_i'*s_i:
%   L_i*L_i_d = s_i'*s_i_d ,  s_i_d = p_d + omega x r_i ,  r_i = R*P_i
%   => L_d = J*Xd ,  J(i,:) = [u_i' , (r_i x u_i)'*E] ,  u_i = s_i/L_i
% Aceleracao - derivando de novo:
%   L_i*L_i_dd = s_i_d'*s_i_d + s_i'*s_i_dd - L_i_d^2
%   s_i_dd = p_dd + omega_d x r_i + omega x (omega x r_i)
%   omega_d = E*eta_dd + E_d*eta_d
if nargin < 2 || isempty(Xd),  Xd  = zeros(6,1); end
if nargin < 3 || isempty(Xdd), Xdd = zeros(6,1); end
X = X(:); Xd = Xd(:); Xdd = Xdd(:);

p = X(1:3); eta = X(4:6);
[R, E, ~, dE_dth, dE_dpsi] = stewart_rotacao(eta);
w  = E*Xd(4:6);
Ed = dE_dth*Xd(5) + dE_dpsi*Xd(6);
wd = E*Xdd(4:6) + Ed*Xd(4:6);

L = zeros(6,1); Ld = L; Ldd = L; J = zeros(6,6);
for i = 1:6
    r  = R*par.P(:,i);
    s  = p + r - par.B(:,i);
    L(i) = norm(s);
    u  = s/L(i);
    J(i,:) = [u.', cross(r,u).'*E];
    sd  = Xd(1:3) + cross(w, r);
    sdd = Xdd(1:3) + cross(wd, r) + cross(w, cross(w, r));
    Ld(i)  = u.'*sd;
    Ldd(i) = (sd.'*sd + s.'*sdd - Ld(i)^2)/L(i);
end
end
