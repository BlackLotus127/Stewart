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
%
% ---------------- TEORIA E METODO USADOS ----------------
% TEORIA : mesma trajetoria do bloco de planejamento (Cap. 5) + cinematica
%          inversa (Cap. 2/3) para verificar o espaco de trabalho ANTES da
%          simulacao (PDF 7.4; orientacoes do professor): cursos, juntas U/S
%          e interferencia.
% METODO : amostragem em dt = 1 ms das funcoes dos blocos.
% ---------------------------------------------------------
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
    [tr.L(:,k), tr.Ld(:,k), tr.Ldd(:,k)] = bl_ci(tr.X(:,k), tr.Xd(:,k), tr.Xdd(:,k), par);
end
tr.tipo = tipo; tr.t = t; tr.T = t(end);
tr.par_traj = par.traj;
tr.superficie = superficie(par.traj);
tr.dentro_dos_cursos = all(all(tr.L >= par.Lmin - 1e-12)) && all(all(tr.L <= par.Lmax + 1e-12));
% juntas passivas e interferencia ao longo do caminho (PDF 7.4)
tr.angU_max = 0; tr.angS_max = 0; tr.d_min = inf;
for k = 1:N
    [aU, aS, d] = bl_juntas(tr.X(:,k), par);
    tr.angU_max = max(tr.angU_max, max(aU)); tr.angS_max = max(tr.angS_max, max(aS)); tr.d_min = min(tr.d_min, d);
end
tr.juntas_ok = tr.angU_max <= par.angU_max && tr.angS_max <= par.angS_max && tr.d_min >= par.d_min;
% singularidades ao longo do caminho (PDF 6.3): menor valor singular do
% Jacobiano escalado, maior numero de condicao e menor cos(theta)
tr.sigma_min = inf; tr.cond_max = 0; tr.costh_min = inf;
for k = 1:N
    s = bloco_singularidade(tr.X(:,k), par);
    tr.sigma_min = min(tr.sigma_min, s(1)); tr.cond_max = max(tr.cond_max, s(2));
    tr.costh_min = min(tr.costh_min, s(3));
end
end

%% ---------------- funcao local ----------------
function S = superficie(tp)
% SUPERFICIE  Superficie z = f(x,y) para DESENHO (vetorizada).
% As mesmas formulas do bloco de planejamento (blocos/bl_pose_superficie);
% o teste testar_stewart (parte dos blocos) confere que o TCP fica sobre esta superficie.
switch tp.tipo
    case 1
        S.f = @(x,y) tp.zt + tan(tp.a_plano)*x + 0*y;
        S.nome = 'Plano inclinado (12 graus)';
        S.lim = [-0.12 0.12 -0.12 0.12];
    case 2
        S.f = @(x,y) tp.zc - tp.C*sqrt(max(1 - ((x-tp.xc)/tp.A).^2 - ((y-tp.yc)/tp.B).^2, 1e-9));
        S.nome = sprintf('Elipsoide (a=%.2f, b=%.2f, c=%.2f m)', tp.A, tp.B, tp.C);
        S.lim = [tp.xc-0.9*tp.A tp.xc+0.9*tp.A tp.yc-0.9*tp.B tp.yc+0.9*tp.B];
    otherwise
        S.f = @(x,y) tp.zt + tp.Aw*sin(tp.kx*x).*cos(tp.ky*y) + tp.kxy*x.*y;
        S.nome = 'Superficie qualquer';
        S.lim = [-0.12 0.12 -0.12 0.12];
end
end
