function [X, residuo] = bloco_cinematica_direta(L, par)
% CINEMATICA DIRETA: comprimentos medidos das pernas -> pose do disco,
% por Newton-Raphson dentro do Simulink (chute inicial: pose home, que
% escolhe o modo de montagem com o disco acima da base).
[X, residuo] = bl_cd(L(:), par.X_home, par);
end

function [X, residuo] = bl_cd(L, X0, par)
% Cinematica direta (cadeia fechada, sem formula fechada):
% resolve as 6 equacoes de fechamento f_i(X) = ||p + R*P_i - B_i|| - L_i = 0
% por Newton-Raphson com o Jacobiano da inversa:  X <- X - J(X) \ f(X)
% Numero fixo de iteracoes (compativel com o Simulink) e passo limitado
% para nao saltar para outro modo de montagem. X0 = chute inicial.
X = X0(:); z6 = zeros(6,1);
residuo = 0;
for k = 1:30
    [Lk, ~, ~, J] = bl_ci(X, z6, z6, par);
    f = Lk - L(:);
    residuo = max(abs(f));
    if residuo < 1e-13
        break;
    end
    passo = -(J\f);
    escala = max([1, norm(passo(1:3))/0.05, norm(passo(4:6))/0.2]);
    X = X + passo/escala;
end
end
