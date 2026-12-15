function [Lref, dLref, ddLref] = bloco_cinematica_inversa(X, dX, ddX, par)
% CINEMATICA INVERSA: pose desejada do disco -> comprimentos das pernas
% (e suas derivadas), calculada dentro do Simulink.
%
% ---------------- TEORIA E METODO USADOS ----------------
% TEORIA : cinematica inversa (Cap. 2/3; PDF 5.3) - ver bl_ci.
% METODO : analitico, exato, sem iteracao.
% ---------------------------------------------------------
[Lref, dLref, ddLref] = bl_ci(X(:), dX(:), ddX(:), par);
end
