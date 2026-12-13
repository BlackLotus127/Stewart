function [Lref, dLref, ddLref] = bloco_cinematica_inversa(X, dX, ddX, par)
% CINEMATICA INVERSA: pose desejada do disco -> comprimentos das pernas
% (e suas derivadas), calculada dentro do Simulink.
[Lref, dLref, ddLref] = bl_ci(X(:), dX(:), ddX(:), par);
end
