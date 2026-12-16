function [ddq, lambda] = bloco_dinamica_EL(F, q, dq, par)
% DINAMICA DIRETA - Euler-Lagrange com multiplicadores (sistema do quadro, A x = b):
%   [ M     Jphi' ] [ q_dd   ]   [ tau - H1 - H2 - G ]
%   [ Jphi  0     ] [ lambda ] = [ -Jphi_d*q_d       ]
%   tau = [0_6 ; F]  (atuadores agem so em L_i)
%
% ---------------- TEORIA E METODO USADOS ----------------
% TEORIA : dinamica direta de Euler-Lagrange com multiplicadores para cadeia
%          fechada (Cap. 4 + quadro 11/11; PDF 5.6): sistema A*x = b do quadro.
% METODO : sistema linear 18x18 por '\'; q_dd vai para os integradores do
%          Simulink (solver ode4, passo 1 ms). Sem Baumgarte.
% ---------------------------------------------------------
q = q(:); dq = dq(:);
% planta: disco com a carga que o controlador desconhece (teste de robustez;
% par.carga = 0 -> modelo nominal). k = (mp + carga)/mp em massa e inercia.
pl = par;
k = (par.mp + par.carga)/par.mp;
pl.mp = par.mp*k; pl.Ip = par.Ip*k;
[M, H1, H2, G] = bl_modelo(q, dq, pl, 1);
[~, Jphi, Jphid_qd] = bl_restricoes(q, dq, par);
tau = [zeros(6,1); F(:)];
A = [M, Jphi.'; Jphi, zeros(6,6)];
b = [tau - H1 - H2 - G;
     -Jphid_qd];
x = A\b;
ddq = x(1:12);
lambda = x(13:18);
end
