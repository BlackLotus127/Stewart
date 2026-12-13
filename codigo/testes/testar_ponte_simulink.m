function testar_ponte_simulink()
% TESTAR_PONTE_SIMULINK  Executa o TEXTO EXATO de cada bloco MATLAB Function
% (stewart_codigo_blocos: bloco principal + funcoes locais), fora do
% Simulink, ligado como no modelo:
%   Clock -> Planejamento -> CI -> Controlador -> Dinamica EL -> 2 integradores
% e compara com stewart_simular, que usa a biblioteca independente
% (stewart_*.m). Tambem confere a trajetoria (TCP sobre a superficie,
% referencial da ferramenta ortonormal com z = normal).
% Rode na pasta codigo:   addpath('testes'); testar_ponte_simulink
par = parametros_stewart();
nf = 0;

% grava cada bloco como funcao autocontida numa pasta temporaria
pasta = tempname; mkdir(pasta);
c = stewart_codigo_blocos();
nomes = fieldnames(c);
for k = 1:numel(nomes)
    txt = c.(nomes{k});
    assert(isempty(strfind(txt, 'extrinsic')), 'bloco ainda chama codigo externo');
    nome_fun = regexp(txt, 'function\s+[^=]*=\s*(\w+)', 'tokens', 'once');
    fid = fopen(fullfile(pasta, [nome_fun{1} '.m']), 'w'); fprintf(fid, '%s', txt); fclose(fid);
end
% esconde a pasta blocos/ para garantir que so o texto dos blocos e usado
pb = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'blocos');
rmpath(pb); addpath(pasta); rehash;
limpa = onCleanup(@() restaura(pasta, pb));
fprintf('Blocos autocontidos (sem chamadas externas):\n');
for k = 1:numel(nomes)
    fprintf('   %-20s %5d linhas\n', nomes{k}, numel(strfind(c.(nomes{k}), newline)));
end

for tipo = {'plano', 'elipsoide', 'livre'}
    par.traj = stewart_param_trajetoria(tipo{1}, par, struct('T', 1.0, 'espera', 0.2));
    S = stewart_superficie(par.traj);
    % trajetoria pelo bloco de planejamento
    tt = linspace(0, par.traj.Ttotal, 121); errS = 0; errR = 0;
    for k = 1:numel(tt)
        X = bloco_planejamento(tt(k), par);
        R = stewart_rotacao(X(4:6)); P = X(1:3) + R*par.e;
        errS = max(errS, abs(P(3) - S.f(P(1), P(2))));
        errR = max(errR, norm(R.'*R - eye(3)));
    end
    nf = verifica(sprintf('%-9s TCP sobre a superficie', tipo{1}), errS, 1e-12, nf);
    nf = verifica(sprintf('%-9s referencial ortonormal', tipo{1}), errR, 1e-12, nf);

    % cadeia dos blocos (RK4, passo do ode4) x referencia independente
    dt = 2e-3; t = (0:dt:par.traj.Ttotal).'; N = numel(t);
    q = stewart_estado_completo(bloco_planejamento(0, par) + [0;0;-0.004;0;0;0], zeros(6,1), zeros(6,1), par);
    y = [q; zeros(12,1)];
    Lsl = zeros(6,N); Fsl = zeros(6,N);
    for k = 1:N
        [dy, Fsl(:,k)] = passo(t(k), y, par);
        Lsl(:,k) = y(7:12);
        if k == N, break; end
        k1 = dy;
        k2 = passo(t(k)+dt/2, y + dt/2*k1, par);
        k3 = passo(t(k)+dt/2, y + dt/2*k2, par);
        k4 = passo(t(k)+dt,   y + dt*k3, par);
        y = y + dt/6*(k1 + 2*k2 + 2*k3 + k4);
    end
    [ddq] = bloco_dinamica_EL(Fsl(:,end), y(1:12), y(13:24), par);
    T = bloco_termos(y(1:12), y(13:24), ddq, par);
    Phi = bloco_restricoes(y(1:12), y(13:24), par);
    nf = verifica(sprintf('%-9s termos = forca aplicada', tipo{1}), norm(sum(T,2) - Fsl(:,end)), 1e-9, nf);
    nf = verifica(sprintf('%-9s Phi ~ 0 no fim', tipo{1}), norm(Phi), 1e-9, nf);

    addpath(pb);   % referencia: trajetoria amostrada em dt/2 (pontos do RK4)
    tr = stewart_trajetoria(tipo{1}, par, struct('T', 1.0, 'espera', 0.2, 'dt', dt/2));
    rmpath(pb); addpath(pasta); rehash;
    res = stewart_simular(tr, par, struct('dt', dt));
    nf = verifica(sprintf('%-9s blocos = biblioteca (L)', tipo{1}), max(abs(Lsl(:) - res.L(:))), 1e-10, nf);
    nf = verifica(sprintf('%-9s blocos = biblioteca (F)', tipo{1}), max(abs(Fsl(:) - res.F(:))), 1e-7, nf);
end
if nf == 0, fprintf('\nTODOS OS TESTES DOS BLOCOS PASSARAM.\n'); else, error('%d teste(s) falharam.', nf); end
end

function [dy, F] = passo(tt, y, par)
[X, dX, ddX] = bloco_planejamento(tt, par);
[Lref, dLref, ddLref] = bloco_cinematica_inversa(X.', dX.', ddX.', par);   % sinais 1-D (linha)
q = y(1:12); dq = y(13:24);
F = bloco_controlador(Lref, dLref, ddLref, q, dq, par);
ddq = bloco_dinamica_EL(F, q, dq, par);
dy = [dq; ddq];
end

function nf = verifica(nome, erro, tol, nf)
ok = erro <= tol;
if ok, tag = ' OK '; else, tag = 'FALHA'; nf = nf + 1; end
fprintf('[%s] %-40s erro = %.2e\n', tag, nome, erro);
end

function restaura(pasta, pb)
rmpath(pasta); addpath(pb);
end
