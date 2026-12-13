%% RODAR_STEWART  Roteiro completo da plataforma de Stewart (v2).
% Rode na pasta "codigo":   >> rodar_stewart
%
% 1) desenho simples da plataforma
% 2) espaco de trabalho ANTES da trajetoria
% 3) trajetoria sobre a superficie (plano / elipsoide / livre) com o
%    referencial da ferramenta (tangente, normal, produto vetorial)
% 4) Simulink: Planejamento -> CI -> Controlador -> Dinamica EL -> Integradores,
%    mais Cinematica Direta e Dinamica Inversa (forca calculada)
%    (todas as contas dentro dos blocos; do MATLAB vao so parametros constantes)
% 5) graficos do relatorio + animacao
clear; close all; clc;
pasta = fileparts(mfilename('fullpath'));
if isempty(pasta), pasta = pwd; end
addpath(pasta);

%% ===================== ESCOLHAS DO USUARIO =====================
superficie    = 'plano';   % 'plano' | 'elipsoide' | 'livre' | 'todas'
usar_simulink = true;      % false -> mesmas funcoes dos blocos sem Simulink (testes/simular_sem_simulink)
ts_desejado   = 0.25;      % tempo de assentamento do controlador [s]
criterio      = 0.02;      % 0.02 (2%) ou 0.05 (5%)
zeta          = 1.0;       % amortecimento (1 = critico)
animar        = true;
%% ===============================================================

par = parametros_stewart('ts', ts_desejado, 'criterio', criterio, 'zeta', zeta);
fprintf('Ganhos automaticos: wn = %.2f rad/s, Kp = %.1f, Kd = %.2f (ts = %.2f s, %g%%)\n', ...
    par.ctrl.wn, par.ctrl.Kp, par.ctrl.Kd, par.ctrl.ts, 100*par.ctrl.criterio);

%% 1) Desenho simples  e  2) workspace ANTES da trajetoria (abas da mesma janela)
[figPlat, abaPlat] = stewart_figura('Plataforma de Stewart', 900, 650);
stewart_desenhar(axes('Parent', abaPlat('Desenho')), par.X_home, par);
title('Stewart 6-UPS: base (cinza), disco (azul), cilindro + haste em cada perna');
ws = stewart_workspace(par, [0;0;0], axes('Parent', abaPlat('Workspace')));
fprintf('Workspace (orientacao fixa): %d pontos, volume %.4f m^3\n', size(ws.pontos,2), ws.volume);

if strcmpi(superficie, 'todas'), lista = {'plano','elipsoide','livre'}; else, lista = {superficie}; end
resultados = struct();
for s = 1:numel(lista)
    %% 3) Trajetoria
    tr = stewart_trajetoria(lista{s}, par);
    if ~tr.dentro_dos_cursos
        error('A trajetoria em "%s" sai dos cursos das pernas. Ajuste a superficie.', lista{s});
    end
    stewart_workspace(par, [0;0;0], axes('Parent', abaPlat(['Workspace + ' lista{s}])), tr);

    %% 4) Simulacao
    X0 = tr.X(:,1) + [0;0;-0.004;0;0;0];        % pequeno erro inicial (4 mm em z)
    q0 = [X0; bl_ci(X0, zeros(6,1), zeros(6,1), par)];
    qd0 = zeros(12,1);
    if usar_simulink
        % do MATLAB vao so parametros constantes (par) e condicoes iniciais (q0, qd0)
        par.traj = tr.par_traj;
        % recria o modelo se nao existe ou se o gerador/codigo dos blocos mudou
        info_slx = dir(fullfile(pasta, 'stewart_EL.slx'));
        info_ger = [dir(fullfile(pasta, 'criar_modelo_simulink_stewart.m')); dir(fullfile(pasta, 'stewart_codigo_blocos.m')); ...
                    dir(fullfile(pasta, 'blocos', '*.m'))];
        if isempty(info_slx) || any([info_ger.datenum] > info_slx.datenum)
            criar_modelo_simulink_stewart(pasta);
        end
        open_system('stewart_EL');
        out = sim('stewart_EL', 'StopTime', num2str(tr.T));
        res = stewart_ler_simulink(out);
    else
        addpath(fullfile(pasta, 'testes'));
        res = simular_sem_simulink(tr, par);
    end

    %% 5) Graficos e animacao
    stewart_graficos(res, tr, par, tr.superficie.nome);
    resultados.(lista{s}) = res;
    if animar, stewart_animar(res, tr, par); end
end
