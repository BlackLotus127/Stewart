function [F, lambda, T] = bl_dinamica_inversa(q, qd, qdd, par, fm)
% Dinamica inversa com multiplicadores:  [S , -Jphi'] [F ; lambda] = M*q_dd + H1 + H2 + G
% S = [0_6 ; I_6]. Linear no lado direito -> uma coluna por termo:
% T(:,j) = parcela da forca de cada perna devida a: inercial, centrifugo, Coriolis, gravitacional
%
% ---------------- TEORIA E METODO USADOS ----------------
% TEORIA : dinamica inversa de Euler-Lagrange com multiplicadores de Lagrange
%          (Cap. 4 + quadro 11/11; PDF 5.6): Q + tau = M*q_dd + H1 + H2 + G
%          + Jphi'*lambda. Dado q, q_d, q_dd, resolve as forcas F das pernas
%          e as forcas de vinculo lambda.
% METODO : sistema linear 12x12 resolvido por '\' (eliminacao gaussiana);
%          linearidade no lado direito separa os 4 termos (analise de termos).
% ---------------------------------------------------------
[M, H1, H2, G] = bl_modelo(q, qd, par, fm);
[~, Jphi] = bl_restricoes(q, qd, par);
A = [[zeros(6,6); eye(6)], -Jphi.'];
X = A\[M*qdd, H1, H2, G];
T = X(1:6,:);
F = sum(T, 2);
lambda = sum(X(7:12,:), 2);
end
