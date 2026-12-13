function [X, Xd, info] = stewart_cinematica_direta(L, X0, par, Ld)
% STEWART_CINEMATICA_DIRETA  Comprimentos das pernas -> pose do disco.
%
% Cadeia fechada: nao ha formula fechada. Resolve-se o sistema de 6
% equacoes nao lineares (as mesmas 6 restricoes de fechamento)
%   f_i(X) = ||p + R(eta)*P_i - B_i|| - L_i = 0 ,  i = 1..6
% por Newton-Raphson, com o Jacobiano J da inversa (Cap. 3):
%   X_(k+1) = X_k - J(X_k) \ f(X_k)
% X0 escolhe o modo de montagem (disco acima da base). Convergencia local:
% outras poses podem satisfazer os mesmos L.
% Velocidade direta (opcional): Xd = J \ Ld.
if nargin < 2 || isempty(X0), X0 = par.X_home; end
X = X0(:); L = L(:);
info = struct('convergiu', false, 'iteracoes', 0, 'residuo', inf);
for k = 1:50
    [Lk, ~, ~, J] = stewart_cinematica_inversa(X, [], [], par);
    f = Lk - L;
    info.iteracoes = k; info.residuo = norm(f, inf);
    if info.residuo < 1e-12, info.convergiu = true; break; end
    passo = -J\f;
    % limita o passo para nao saltar de modo de montagem
    escala = max([1, norm(passo(1:3))/0.05, norm(passo(4:6))/0.2]);
    X = X + passo/escala;
end
info.convergiu = info.residuo < 1e-9;
Xd = zeros(6,1);
if nargin > 3 && ~isempty(Ld)
    [~, ~, ~, J] = stewart_cinematica_inversa(X, [], [], par);
    Xd = J\Ld(:);
end
end
