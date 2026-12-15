function dXcd = bloco_cinematica_direta(Xcd, dq, par)
% CINEMATICA DIRETA DIFERENCIAL (Cap. 3, Jacobiano inverso): a partir das
% velocidades medidas das pernas, L_d = dq(7:12), obtem-se a velocidade do disco
%   X_d = J(X)^-1 * L_d ,   J(i,:) = [u_i' , (r_i x u_i)'*E]
% e um integrador (fora do bloco) da a pose X da cinematica direta, partindo
% da pose inicial conhecida. Sem metodo iterativo.
z6 = zeros(6,1);
[~, ~, ~, J] = bl_ci(Xcd(:), z6, z6, par);
dXcd = J \ dq(7:12);
end
