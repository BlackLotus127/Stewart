function tr = stewart_trajetoria(tipo, par, opc)
% STEWART_TRAJETORIA  Amostra no MATLAB a MESMA trajetoria que o bloco
% "Planejamento de Trajetoria" calcula dentro do Simulink. Serve para o
% workspace (antes da simulacao), para conferir os cursos e para os
% graficos de desejado x obtido.
%
%   tr = stewart_trajetoria('plano'|'elipsoide'|'livre', par, opc)
%   opc.T, opc.espera (ver stewart_param_trajetoria), opc.dt (padrao 1e-3)
%
% tr.par_traj -> copie para par.traj antes de simular.
% Referencial da ferramenta: z = normal, x = tangente, y = z x x (v2 p.3).
if nargin < 3, opc = struct(); end
dt = 1e-3; if isfield(opc, 'dt'), dt = opc.dt; end
par.traj = stewart_param_trajetoria(tipo, par, opc);
t = (0:dt:par.traj.Ttotal).';
if abs(t(end) - par.traj.Ttotal) > 1e-12, t(end+1) = par.traj.Ttotal; end
N = numel(t);
tr.X = zeros(6,N); tr.Xd = tr.X; tr.Xdd = tr.X; tr.P_tcp = zeros(3,N); tr.R_ferr = zeros(3,3,N);
tr.L = zeros(6,N); tr.Ld = tr.L; tr.Ldd = tr.L;
for k = 1:N
    [tr.X(:,k), tr.Xd(:,k), tr.Xdd(:,k)] = bloco_planejamento(t(k), par);
    R = bl_rotacao(tr.X(4:6,k));
    tr.R_ferr(:,:,k) = R;
    tr.P_tcp(:,k) = tr.X(1:3,k) + R*par.e;
    [tr.L(:,k), tr.Ld(:,k), tr.Ldd(:,k)] = stewart_cinematica_inversa(tr.X(:,k), tr.Xd(:,k), tr.Xdd(:,k), par);
end
tr.tipo = tipo; tr.t = t; tr.T = t(end);
tr.par_traj = par.traj;
tr.superficie = stewart_superficie(par.traj);
tr.dentro_dos_cursos = all(all(tr.L >= par.Lmin - 1e-12)) && all(all(tr.L <= par.Lmax + 1e-12));
end
