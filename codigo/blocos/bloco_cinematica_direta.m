function dXcd = bloco_cinematica_direta(Xcd, dq, par)
% CINEMATICA DIRETA DIFERENCIAL (Cap. 3, Jacobiano inverso): a partir das
% velocidades medidas das pernas, L_d = dq(7:12), obtem-se a velocidade do disco
%   X_d = J(X)^-1 * L_d ,   J(i,:) = [u_i' , (r_i x u_i)'*E]
% e um integrador (fora do bloco) da a pose X da cinematica direta, partindo
% da pose inicial conhecida. Sem metodo iterativo.
%
% ---------------- TEORIA E METODO USADOS ----------------
% TEORIA : cinematica direta diferencial (Cap. 3): inversa do Jacobiano
%          X_d = J^-1 * L_d, seguida de integracao no tempo (diagrama de
%          integradores do quadro).
% METODO : sistema linear 6x6 por '\' + bloco Integrator do Simulink.
%          Nao usa Newton-Raphson (so Cap. 3).
% ---------------------------------------------------------
z6 = zeros(6,1);
[~, ~, ~, J] = bl_ci(Xcd(:), z6, z6, par);
dXcd = J \ dq(7:12);
end
