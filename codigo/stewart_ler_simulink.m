function res = stewart_ler_simulink(out)
% STEWART_LER_SIMULINK  Converte a saida do sim('stewart_EL') para o mesmo
% formato de testes/simular_sem_simulink (campos t, q, qd, qdd, X, L, F, ...).
v = @(nome) valores(out, nome);
[res.t, q] = v('sl_q');
[~, res.qd]     = v('sl_dq');
[~, res.qdd]    = v('sl_ddq');
[~, res.F]      = v('sl_F');
[~, res.Lref]   = v('sl_Lref');
[~, res.lambda] = v('sl_lambda');
[~, res.Phi]    = v('sl_Phi');
[~, res.Fcalc]  = v('sl_Fcalc');          % dinamica inversa (bloco)
[~, res.Xcd]    = v('sl_Xcd');            % cinematica direta (bloco)
[~, res.Xref]   = v('sl_Xref');
[~, T]          = v('sl_termos');           % 6 x 5 x N
res.q = q; res.X = q(1:6,:); res.L = q(7:12,:);
nomes = {'inercial','centrifugo','coriolis','atrito','gravitacional'};
for j = 1:5, res.termos.(nomes{j}) = squeeze(T(:,j,:)); end
end

function [t, M] = valores(out, nome)
s = out.get(nome);
t = s.time(:);
M = s.signals.values;
if ndims(M) == 2
    M = M.';                                 % N x n -> n x N (sinal 1-D)
elseif size(M, 2) == 1
    M = reshape(M, size(M,1), []);           % n x 1 x N -> n x N (sinal 2-D coluna)
end                                          % 6 x 5 x N (termos) fica como esta
end
