function [qdd, lambda, m] = stewart_dinamica_direta(q, qd, F, par, Qext)
% STEWART_DINAMICA_DIRETA  Forcas nos atuadores -> aceleracoes (Cap. 4).
%
% Euler-Lagrange com multiplicadores de Lagrange, exatamente o sistema
% "Ax = b" do quadro (fechar a cadeia):
%
%   [ M     Jphi' ] [ q_dd   ]   [ tau - H1 - H2 - D - G + Qext        ]
%   [ Jphi  0     ] [ lambda ] = [ -Jphi_d*q_d - 2a*Phi_d - b^2*Phi   ]
%        18 x 18      18 x 1                  18 x 1
%
%   tau = [0_6 ; F]  : os atuadores so agem nas coordenadas L_i.
%   a, b : Baumgarte (par.baum_alfa/beta). Com a=b=0 e o quadro literal.
% Em seguida, como no diagrama do professor, q_dd -> integrador -> q_d
% -> integrador -> q.
if nargin < 5 || isempty(Qext), Qext = zeros(12,1); end
m = stewart_modelo_dinamico(q, qd, par);
[Phi, Jphi, Jphid_qd, Phid] = stewart_restricoes(q, qd, par);
tau = [zeros(6,1); F(:)];
A = [m.M, Jphi.'; Jphi, zeros(6)];
b = [tau - m.H1 - m.H2 - m.D - m.G + Qext;
     -Jphid_qd - 2*par.baum_alfa*Phid - par.baum_beta^2*Phi];
x = A\b;
qdd = x(1:12);
lambda = x(13:18);
end
