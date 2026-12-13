function [res, tr] = stewart_executar(superficie, par, usar_simulink)
% STEWART_EXECUTAR  Uma simulacao completa para uma superficie:
%   trajetoria -> (re)cria o modelo se preciso -> sim('stewart_EL') -> le os sinais
% Usado pelo app (app_stewart_dinamica).
%   superficie : 'plano' | 'elipsoide' | 'livre'
%   usar_simulink = false -> mesmas funcoes dos blocos sem Simulink (testes/)
if nargin < 3, usar_simulink = true; end
pasta = fileparts(mfilename('fullpath'));

tr = stewart_trajetoria(superficie, par);
if ~tr.dentro_dos_cursos
    error('A trajetoria em "%s" sai dos cursos das pernas. Ajuste a superficie.', superficie);
end
X0 = tr.X(:,1) + [0;0;-0.004;0;0;0];          % pequeno erro inicial (4 mm em z)
q0 = [X0; bl_ci(X0, zeros(6,1), zeros(6,1), par)];
qd0 = zeros(12,1);

if usar_simulink
    % do MATLAB vao so parametros constantes (par) e condicoes iniciais (q0, qd0)
    par.traj = tr.par_traj;
    assignin('base', 'par', par);
    assignin('base', 'q0', q0);
    assignin('base', 'qd0', qd0);
    stewart_preparar_modelo(false);      % usa o .slx existente
    out = sim('stewart_EL', 'StopTime', num2str(tr.T));
    res = stewart_ler_simulink(out);
else
    addpath(fullfile(pasta, 'testes'));
    res = simular_sem_simulink(tr, par);
end
res.superficie = superficie;
end
