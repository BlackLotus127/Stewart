function [F, lambda, termos] = stewart_dinamica_inversa(q, qd, qdd, par, Qext, fator_massa)
% STEWART_DINAMICA_INVERSA  Movimento desejado -> forcas dos atuadores.
%
% Da equacao de movimento com multiplicadores:
%   S*F - Jphi'*lambda = M*q_dd + H1 + H2 + D + G - Qext ,  S = [0_6; I_6]
% sao 12 equacoes e 12 incognitas (6 forcas F + 6 multiplicadores lambda):
%   [ S , -Jphi' ] * [F ; lambda] = rhs
%
% Como o sistema e linear em rhs, a forca de cada perna se separa na soma
% das contribuicoes de cada termo (v2 p.3 "Analise dos termos"):
%   F = F_inercial + F_centrifugo + F_coriolis + F_atrito + F_gravitacional
% q, q_d, q_dd devem respeitar as restricoes (use stewart_estado_completo).
if nargin < 5 || isempty(Qext), Qext = zeros(12,1); end
if nargin < 6, fator_massa = 1; end
m = stewart_modelo_dinamico(q, qd, par, fator_massa);
[~, Jphi] = stewart_restricoes(q, qd, par);
A = [[zeros(6); eye(6)], -Jphi.'];
cols = [m.M*qdd(:), m.H1, m.H2, m.D, m.G, -Qext];
X = A\cols;                         % uma solucao por termo
x = sum(X, 2);
F = x(1:6);
lambda = x(7:12);
termos.inercial     = X(1:6,1);
termos.centrifugo   = X(1:6,2);
termos.coriolis     = X(1:6,3);
termos.atrito       = X(1:6,4);
termos.gravitacional= X(1:6,5);
termos.externo      = X(1:6,6);
end
