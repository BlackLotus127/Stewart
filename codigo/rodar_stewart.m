%% RODAR_STEWART  Roteiro completo da plataforma de Stewart (v2).
% Rode na pasta "codigo":   >> rodar_stewart
%
% 1) desenho simples da plataforma
% 2) espaco de trabalho ANTES da trajetoria
% 3) trajetoria sobre a superficie (plano / elipsoide / livre) com o
%    referencial da ferramenta (tangente, normal, produto vetorial)
% 4) Simulink: Planejamento -> CI -> Controlador -> Dinamica EL -> Integradores
% 5) graficos do relatorio + animacao
clear; close all; clc;
pasta = fileparts(mfilename('fullpath'));
if isempty(pasta), pasta = pwd; end
addpath(pasta);

%% ===================== ESCOLHAS DO USUARIO =====================
superficie    = 'plano';   % 'plano' | 'elipsoide' | 'livre' | 'todas'
usar_simulink = true;      % false -> mesma cadeia em MATLAB puro (stewart_simular)
ts_desejado   = 0.25;      % tempo de assentamento do controlador [s]
criterio      = 0.02;      % 0.02 (2%) ou 0.05 (5%)
zeta          = 1.0;       % amortecimento (1 = critico)
animar        = true;
%% ===============================================================

par = parametros_stewart('ts', ts_desejado, 'criterio', criterio, 'zeta', zeta);
fprintf('Ganhos automaticos: wn = %.2f rad/s, Kp = %.1f, Kd = %.2f (ts = %.2f s, %g%%)\n', ...
    par.ctrl.wn, par.ctrl.Kp, par.ctrl.Kd, par.ctrl.ts, 100*par.ctrl.criterio);

%% 1) Desenho simples
tela = get(0, 'ScreenSize');
figure('Name', 'Plataforma de Stewart - desenho', 'NumberTitle', 'off', ...
    'Position', [0.1*tela(3) 0.1*tela(4) 0.55*tela(3) 0.75*tela(4)]);
stewart_desenhar(gca, par.X_home, par);
title('Stewart 6-UPS: base (cinza), disco (azul), cilindro + haste em cada perna');

%% 2) Espaco de trabalho antes da trajetoria
figure('Name', 'Workspace', 'NumberTitle', 'off', ...
    'Position', [0.15*tela(3) 0.1*tela(4) 0.65*tela(3) 0.75*tela(4)]);
ws = stewart_workspace(par, [0;0;0], gca);
fprintf('Workspace (orientacao fixa): %d pontos, volume %.4f m^3\n', size(ws.pontos,2), ws.volume);

if strcmpi(superficie, 'todas'), lista = {'plano','elipsoide','livre'}; else, lista = {superficie}; end
resultados = struct();
for s = 1:numel(lista)
    %% 3) Trajetoria
    tr = stewart_trajetoria(lista{s}, par);
    if ~tr.dentro_dos_cursos
        error('A trajetoria em "%s" sai dos cursos das pernas. Ajuste a superficie.', lista{s});
    end
    figure('Name', ['Workspace + trajetoria: ' lista{s}], 'NumberTitle', 'off', ...
        'Position', [0.15*tela(3) 0.1*tela(4) 0.65*tela(3) 0.75*tela(4)]);
    stewart_workspace(par, [0;0;0], gca, tr);

    %% 4) Simulacao
    q0 = stewart_estado_completo(tr.X(:,1) + [0;0;-0.004;0;0;0], zeros(6,1), zeros(6,1), par);
    qd0 = zeros(12,1);
    if usar_simulink
        sl_X = [tr.t tr.X.']; sl_Xd = [tr.t tr.Xd.']; sl_Xdd = [tr.t tr.Xdd.']; sl_T = tr.T;
        if ~exist(fullfile(pasta, 'stewart_EL.slx'), 'file')
            criar_modelo_simulink_stewart(pasta);
        end
        open_system('stewart_EL');
        stewart_sl('init', par);
        out = sim('stewart_EL');
        res = stewart_ler_simulink(out);
    else
        res = stewart_simular(tr, par);
    end

    %% 5) Graficos e animacao
    res.Fcalc = stewart_graficos(res, tr, par, tr.superficie.nome);
    resultados.(lista{s}) = res;
    if animar, stewart_animar(res, tr, par); end
end
