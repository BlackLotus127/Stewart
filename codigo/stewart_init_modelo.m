function stewart_init_modelo(mdl)
% STEWART_INIT_MODELO  InitFcn do stewart_EL: roda sozinho ao apertar Run
% no Simulink (com ou sem o app).
%  - garante par, q0 e qd0 no Workspace (se faltarem, usa os padroes:
%    parametros_stewart, superficie de par.traj, 4 mm de erro inicial em z);
%  - gera os arquivos 3D da superficie e da trajetoria de par.traj e aponta
%    os blocos do Mechanics Explorer para eles.
% Para trocar a superficie sem o app:
%   par = parametros_stewart(); par.traj = stewart_param_trajetoria('elipsoide', par);
%   e depois Run (q0 e refeito sozinho para o inicio da nova trajetoria).
%
% ---------------- TEORIA E METODO USADOS ----------------
% TEORIA : nenhuma conta propria; prepara par, q0 (cinematica inversa no
%          inicio da trajetoria) e os arquivos 3D antes do Run.
% METODO : InitFcn do Simulink.
% ---------------------------------------------------------
if nargin < 1, mdl = bdroot; end
pasta = fileparts(mfilename('fullpath'));
addpath(pasta); addpath(fullfile(pasta, 'blocos'));

if evalin('base', 'exist(''par'', ''var'')')
    par = evalin('base', 'par');
else
    par = parametros_stewart();
    assignin('base', 'par', par);
end
% par de uma versao anterior (sem a lei de movimento): completa os campos novos
if ~isfield(par, 'lei') || ~isfield(par, 'carga') || ~isfield(par.traj, 'lei')
    pn = parametros_stewart('ts', par.ctrl.ts, 'criterio', par.ctrl.criterio, 'zeta', par.ctrl.zeta);
    nomes_sup = {'plano', 'elipsoide', 'livre'};
    pn.traj = stewart_param_trajetoria(nomes_sup{par.traj.tipo}, pn, struct('T', par.traj.T, 'espera', par.traj.espera));
    par = pn; assignin('base', 'par', par);
end
X0 = bloco_planejamento(0, par) + [0;0;-0.004;0;0;0];
refazer = true;
if evalin('base', 'exist(''q0'', ''var'')')
    q0 = evalin('base', 'q0');
    refazer = numel(q0) ~= 12 || norm(q0(1:3) - X0(1:3)) > 0.02;   % q0 de outra trajetoria
end
if refazer
    assignin('base', 'q0', [X0; bl_ci(X0, zeros(6,1), zeros(6,1), par)]);
end
if ~evalin('base', 'exist(''qd0'', ''var'')')
    assignin('base', 'qd0', zeros(12,1));
end

% superficie e trajetoria da tarefa no 3D
sis = [mdl '/Plataforma 3D (Simscape)'];
try
    if getSimulinkBlockHandle(sis) > 0
        if ~strcmp(get_param(mdl, 'Description'), stewart_preparar_modelo('versao')) || ...
                getSimulinkBlockHandle([sis '/Ref ferramenta x haste']) <= 0
            fprintf(2, ['Este stewart_EL.slx e de uma versao antiga do projeto (dinamica ou referenciais desatualizados).\n' ...
                '   Rode no Command Window:  stewart_preparar_modelo(true); open_system(''stewart_EL'')\n' ...
                '   (ou o botao "Recriar modelo" do app) e aperte Run de novo.\n']);
        end
        [arqS, arqT] = stewart_vis_stl(par);
        b = [sis '/Superficie (tarefa)'];
        if getSimulinkBlockHandle(b) > 0, set_param(b, 'ExtGeomFileName', arqS); end
        b = [sis '/Trajetoria desejada'];
        if getSimulinkBlockHandle(b) > 0, set_param(b, 'ExtGeomFileName', arqT); end
    end
catch ME
    warning('stewart:vis', 'Superficie/trajetoria do 3D nao atualizadas: %s', ME.message);
end
end
