function [L, Ld, Ldd, J] = bl_ci(X, Xd, Xdd, par)
% Cinematica inversa (Cap. 2/3): s_i = p + R*P_i - B_i ; L_i = ||s_i||
%   L_d = J*X_d ,  J(i,:) = [u_i' , (r_i x u_i)'*E] ,  u_i = s_i/L_i
%   L_i_dd = u_i'*s_i_dd + v_i'*(I - u_i*u_i')*v_i/L_i ,  v_i = s_i_d  (PDF 5.3)
%   s_i_dd = p_dd + omega_d x r_i + omega x (omega x r_i),  omega_d = E*eta_dd + E_d*eta_d
%
% ---------------- TEORIA E METODO USADOS ----------------
% TEORIA : cinematica inversa da plataforma paralela (Cap. 2 e 3; PDF 5.2-5.3):
%          equacao vetorial de cada malha fechada base-perna-disco,
%          s_i = p + R*P_i - B_i, e L_i = ||s_i||. Jacobiano das pernas
%          (Cap. 3) L_d = J*X_d e aceleracao derivando mais uma vez.
% METODO : analitico e exato (nao iterativo). J tambem e usado pela
%          cinematica direta diferencial e pelo controlador.
% ---------------------------------------------------------
p = X(1:3);
[R, E, ~, dE_dth, dE_dpsi] = bl_rotacao(X(4:6));
w  = E*Xd(4:6);
Ed = dE_dth*Xd(5) + dE_dpsi*Xd(6);
wd = E*Xdd(4:6) + Ed*Xd(4:6);
L = zeros(6,1); Ld = zeros(6,1); Ldd = zeros(6,1); J = zeros(6,6);
for i = 1:6
    r  = R*par.P(:,i);
    s  = p + r - par.B(:,i);
    L(i) = sqrt(s.'*s);
    u  = s/L(i);
    J(i,1:3) = u.';
    J(i,4:6) = cross(r, u).'*E;
    sd  = Xd(1:3) + cross(w, r);
    sdd = Xdd(1:3) + cross(wd, r) + cross(w, cross(w, r));
    Ld(i)  = u.'*sd;
    Ldd(i) = u.'*sdd + (sd.'*sd - Ld(i)^2)/L(i);
end
end
