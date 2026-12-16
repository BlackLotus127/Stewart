function s = bloco_singularidade(q, par)
% SINGULARIDADES AO LONGO DA TRAJETORIA (PDF 6.1 e 6.3), s = [sigma_min ; cond ; cos(theta)]:
%   Jacobiano escalado (unidades comparaveis):  A = [J_p , J_eta/l_c]
%     L_d/l_c = A*[p_d/l_c ; eta_d] ,  l_c = par.rp (raio do disco)
%   sigma_min(A) -> 0 : singularidade mecanica do mecanismo paralelo (posto J < 6)
%   cond(A) = sigma_max/sigma_min
%   cos(theta) -> 0 : singularidade da carta de Euler ZYX (det E = 0)
% So registra (nao ha DLS: a cinematica inversa da Stewart e analitica e a
% direta usa J^-1 longe das singularidades, como verificado aqui).
%
% ---------------- TEORIA E METODO USADOS ----------------
% TEORIA : singularidades (PDF 6.1, 6.3; Cap. 3 - posto do Jacobiano):
%          "registre o menor valor singular do Jacobiano escalado".
% METODO : valores singulares (svd) do Jacobiano analitico de bl_ci.
% ---------------------------------------------------------
q = q(:); z6 = zeros(6,1);
[~, ~, ~, J] = bl_ci(q(1:6), z6, z6, par);
A = [J(:,1:3), J(:,4:6)/par.rp];
sv = svd(A);
s = [sv(end); sv(1)/sv(end); cos(q(5))];
end
