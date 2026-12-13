function testar_ponte_simulink()
% TESTAR_PONTE_SIMULINK  Executa o codigo EXATO dos blocos MATLAB Function
% (stewart_codigo_blocos) fora do Simulink, ligados como no modelo, e
% compara com stewart_simular. Pega erros de ordem/tamanho de argumentos
% sem precisar do Simulink. Rode na pasta codigo:
%   addpath('testes'); testar_ponte_simulink
par = parametros_stewart();
stewart_sl('init', par);
tr = stewart_trajetoria('plano', par, struct('T', 1.0, 'espera', 0.2, 'dt', 2e-3));

% grava cada bloco como funcao temporaria (sem a linha coder.extrinsic)
pasta = tempname; mkdir(pasta); addpath(pasta);
limpa = onCleanup(@() rmpath(pasta));
c = stewart_codigo_blocos();
nomes = fieldnames(c);
for k = 1:numel(nomes)
    txt = regexprep(c.(nomes{k}), 'coder\.extrinsic\([^\n]*\);', '');
    fid = fopen(fullfile(pasta, [nomes{k} '.m']), 'w'); fprintf(fid, '%s', txt); fclose(fid);
end
rehash;

% mesma cadeia do diagrama, RK4 com os blocos
dt = 2e-3; t = (0:dt:tr.T).'; N = numel(t);
q = stewart_estado_completo(tr.X(:,1) + [0;0;-0.004;0;0;0], zeros(6,1), zeros(6,1), par);
y = [q; zeros(12,1)];
Lsl = zeros(6,N);
for k = 1:N
    Lsl(:,k) = y(7:12);
    if k == N, break; end
    k1 = passo(t(k), y, tr);
    k2 = passo(t(k)+dt/2, y + dt/2*k1, tr);
    k3 = passo(t(k)+dt/2, y + dt/2*k2, tr);
    k4 = passo(t(k)+dt,   y + dt*k3, tr);
    y = y + dt/6*(k1 + 2*k2 + 2*k3 + k4);
end
% blocos de analise, uma chamada
[ddq, ~] = dinamica_EL(zeros(6,1), y(1:12), y(13:24));
T = termos(y(1:12), y(13:24), ddq);
Phi = restricoes(y(1:12), y(13:24));
assert(isequal(size(T), [6 5]) && isequal(size(Phi), [6 1]), 'tamanho errado em termos/restricoes');

res = stewart_simular(tr, par, struct('dt', dt));
erro = max(abs(Lsl(:) - res.L(:)));
fprintf('[%s] blocos do Simulink = stewart_simular   erro = %.2e\n', ternario(erro < 1e-12, ' OK ', 'FALHA'), erro);
if erro >= 1e-12, error('A cadeia dos blocos difere da simulacao de referencia.'); end
end

function dy = passo(tt, y, tr)
% sinais 1-D do From Workspace chegam como vetores linha/coluna: testa linha
X   = interp1(tr.t, tr.X.',   tt);
dX  = interp1(tr.t, tr.Xd.',  tt);
ddX = interp1(tr.t, tr.Xdd.', tt);
[Lref, dLref, ddLref] = cinematica_inversa(X, dX, ddX);
q = y(1:12); dq = y(13:24);
F = controlador(Lref, dLref, ddLref, q, dq);
[ddq, ~] = dinamica_EL(F, q, dq);
dy = [dq; ddq];
end

function s = ternario(c, a, b), if c, s = a; else, s = b; end, end
