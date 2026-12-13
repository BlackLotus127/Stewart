function [F, lambda, T] = bl_dinamica_inversa(q, qd, qdd, par, fm)
% Dinamica inversa com multiplicadores:  [S , -Jphi'] [F ; lambda] = M*q_dd + H1 + H2 + D + G
% S = [0_6 ; I_6]. Linear no lado direito -> uma coluna por termo:
% T(:,j) = parcela da forca de cada perna devida a: inercial, centrifugo, Coriolis, atrito, gravitacional
[M, H1, H2, D, G] = bl_modelo(q, qd, par, fm);
[~, Jphi] = bl_restricoes(q, qd, par);
A = [[zeros(6,6); eye(6)], -Jphi.'];
X = A\[M*qdd, H1, H2, D, G];
T = X(1:6,:);
F = sum(T, 2);
lambda = sum(X(7:12,:), 2);
end
