function testar_ponte_simulink()
% TESTAR_PONTE_SIMULINK  Executa o TEXTO EXATO de cada bloco MATLAB Function
% (stewart_codigo_blocos: bloco principal + funcoes locais), fora do
% Simulink e SEM a pasta blocos/ no path, ligado como no modelo:
%   Clock -> Planejamento -> CI -> Controlador -> Dinamica EL -> 2 integradores
% Confere: blocos autocontidos, TCP sobre a superficie, referencial
% ortonormal, cinematica direta = pose integrada, forca do controlador ~
% forca da dinamica inversa, soma dos termos = forca e Phi ~ 0.
% Rode na pasta codigo:   addpath('testes'); testar_ponte_simulink
par = parametros_stewart();
nf = 0;

% grava cada bloco como funcao autocontida numa pasta temporaria
pasta = tempname; mkdir(pasta);
c = stewart_codigo_blocos();
nomes = fieldnames(c);
c = rmfield(c, 'animacao');   % so desenho (extrinsic de proposito), fora das contas
nomes = fieldnames(c);
for k = 1:numel(nomes)
    txt = c.(nomes{k});
    assert(isempty(strfind(txt, 'extrinsic')), 'bloco de conta chama codigo externo');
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
    addpath(pb);       % superficie para desenho (fora dos blocos)
    tr = stewart_trajetoria(tipo{1}, par, struct('T', 1.0, 'espera', 0.2, 'dt', 0.01));
    rmpath(pb); addpath(pasta); rehash;
    par.traj = tr.par_traj; S = tr.superficie;
    tt = linspace(0, par.traj.Ttotal, 121); errS = 0; errR = 0;
    for k = 1:numel(tt)
        X = bloco_planejamento(tt(k), par);
        R = rot(X(4:6)); P = X(1:3) + R*par.e;
        errS = max(errS, abs(P(3) - S.f(P(1), P(2))));
        errR = max(errR, norm(R.'*R - eye(3)));
    end
    nf = verifica(sprintf('%-9s TCP sobre a superficie', tipo{1}), errS, 1e-12, nf);
    nf = verifica(sprintf('%-9s referencial ortonormal', tipo{1}), errR, 1e-12, nf);

    % cadeia dos blocos (RK4, passo do ode4)
    dt = 2e-3; t = (0:dt:par.traj.Ttotal).'; N = numel(t);
    X0 = bloco_planejamento(0, par) + [0;0;-0.004;0;0;0];
    L0 = bloco_cinematica_inversa(X0, zeros(6,1), zeros(6,1), par);
    y = [X0; L0; zeros(12,1)];
    errCD = 0; errF = 0;
    for k = 1:N
        [dy, F, Xr, dXr, ddXr] = passo(t(k), y, par);
        if t(k) > 0.6      % depois do transitorio do erro inicial
            errCD = max(errCD, norm(bloco_cinematica_direta(y(7:12), par) - y(1:6)));
            errF  = max(errF, norm(F - bloco_dinamica_inversa(Xr, dXr, ddXr, par)));
        end
        if k == N, break; end
        k1 = dy;
        k2 = passo(t(k)+dt/2, y + dt/2*k1, par);
        k3 = passo(t(k)+dt/2, y + dt/2*k2, par);
        k4 = passo(t(k)+dt,   y + dt*k3, par);
        y = y + dt/6*(k1 + 2*k2 + 2*k3 + k4);
    end
    ddq = bloco_dinamica_EL(F, y(1:12), y(13:24), par);
    T = bloco_termos(y(1:12), y(13:24), ddq, par);
    Phi = bloco_restricoes(y(1:12), y(13:24), par);
    nf = verifica(sprintf('%-9s cin. direta = pose integrada', tipo{1}), errCD, 1e-7, nf);   % difere so pela deriva de Phi
    nf = verifica(sprintf('%-9s F controlador ~ F calculada', tipo{1}), errF, 1e-2, nf);
    nf = verifica(sprintf('%-9s termos = forca aplicada', tipo{1}), norm(sum(T,2) - F), 1e-9, nf);
    nf = verifica(sprintf('%-9s Phi ~ 0 no fim', tipo{1}), norm(Phi), 1e-9, nf);
    fprintf('   %-9s erro final das pernas = %.2e m\n', tipo{1}, norm(bloco_cinematica_inversa(bloco_planejamento(t(end), par), zeros(6,1), zeros(6,1), par) - y(7:12)));
end
if nf == 0, fprintf('\nTODOS OS TESTES DOS BLOCOS PASSARAM.\n'); else, error('%d teste(s) falharam.', nf); end
end

function [dy, F, X, dX, ddX] = passo(tt, y, par)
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

function R = rot(eta)
% rotacao ZYX (independente dos blocos)
c = cos(eta); s = sin(eta);
Rx = [1 0 0; 0 c(1) -s(1); 0 s(1) c(1)];
Ry = [c(2) 0 s(2); 0 1 0; -s(2) 0 c(2)];
Rz = [c(3) -s(3) 0; s(3) c(3) 0; 0 0 1];
R = Rz*Ry*Rx;
end

function restaura(pasta, pb)
rmpath(pasta); addpath(pb);
end
