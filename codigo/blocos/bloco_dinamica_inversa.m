function [Fcalc, lambda] = bloco_dinamica_inversa(X, dX, ddX, par)
% DINAMICA INVERSA ao longo da trajetoria DESEJADA (Euler-Lagrange com
% multiplicadores): forca que os atuadores precisam fazer para seguir
% exatamente X(t). Comparada no scope "Forcas" com a saida do controlador.
%   q = [X; L] , L, L_d, L_dd pela cinematica inversa
%   [S , -Jphi'] [F ; lambda] = M*q_dd + H1 + H2 + G
%
% ---------------- TEORIA E METODO USADOS ----------------
% TEORIA : dinamica inversa de Euler-Lagrange com multiplicadores (Cap. 4;
%          PDF 5.6) ao longo da trajetoria desejada - ver bl_dinamica_inversa.
% METODO : cinematica inversa analitica + sistema linear 12x12.
% ---------------------------------------------------------
[L, dL, ddL] = bl_ci(X(:), dX(:), ddX(:), par);
[Fcalc, lambda] = bl_dinamica_inversa([X(:); L], [dX(:); dL], [ddX(:); ddL], par, 1);
end
