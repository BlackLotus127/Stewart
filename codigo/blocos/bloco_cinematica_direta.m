function [X, residuo] = bloco_cinematica_direta(L, par)
% CINEMATICA DIRETA: comprimentos medidos das pernas -> pose do disco,
% por Newton-Raphson dentro do Simulink (chute inicial: pose home, que
% escolhe o modo de montagem com o disco acima da base).
[X, residuo] = bl_cd(L(:), par.X_home, par);
end
