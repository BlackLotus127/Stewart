function [X, residuo] = bloco_cinematica_direta(L, par)
% CINEMATICA DIRETA: comprimentos medidos das pernas -> pose do disco,
% dentro do Simulink (chute inicial: pose home, que escolhe o modo de
% montagem com o disco acima da base). residuo = max_i |Phi_i| final.
[X, residuo] = bl_cd(L(:), par.X_home, par);
end

function [X, residuo] = bl_cd(L, X0, par)
% Cinematica direta da cadeia fechada (sem formula fechada), PDF 5.2 e 6.3:
% resolve as 6 equacoes de fechamento Phi_i(X) = ||p + R*P_i - B_i|| - L_i = 0
% com passos de minimos quadrados amortecidos (DLS), J*dX ~ -Phi:
%   (J'*J + mu^2*I)*dX = -J'*Phi ,   J(i,:) = [u_i' , (r_i x u_i)'*E]
% mu = 0 em boa condicao e cresce (suave, 3s^2 - 2s^3) quando o menor valor
% singular de J cai de sig_alto para sig_baixo. Passo limitado (alfa <= 1)
% para nao saltar de modo de montagem; aceita-se quando todos os 6 residuos
% fecham na tolerancia. Numero fixo de iteracoes (compativel com o Simulink).
sig_baixo = 0.01; sig_alto = 0.05; mu_alto = 0.02;
X = X0(:); z6 = zeros(6,1);
residuo = inf;
for k = 1:30
    [Lk, ~, ~, J] = bl_ci(X, z6, z6, par);
    f = Lk - L(:);
    residuo = max(abs(f));
    if residuo < 1e-13
        break;
    end
    sv = svd(J);
    s = min(max((sig_alto - sv(end))/(sig_alto - sig_baixo), 0), 1);
    mu = mu_alto*(3*s^2 - 2*s^3);
    passo = -((J.'*J + mu^2*eye(6)) \ (J.'*f));
    alfa = 1/max([1, norm(passo(1:3))/0.05, norm(passo(4:6))/0.2]);
    X = X + alfa*passo;
end
end
