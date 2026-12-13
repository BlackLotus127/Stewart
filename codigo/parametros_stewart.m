function par = parametros_stewart(varargin)
% PARAMETROS_STEWART  Todos os dados da plataforma de Stewart 6-UPS.
%
%   par = parametros_stewart()                 -> valores padrao
%   par = parametros_stewart('ts',0.3,'criterio',0.05)  -> troca ganhos
%
% Geometria herdada da 1a parte (app_stewart): rb=0.40 m, rp=0.24 m,
% pares a 20 graus (base) e 10 graus (plataforma), cursos 0.28..0.72 m.
%
% COORDENADAS GENERALIZADAS (dependentes, como no quadro do professor):
%   q = [x y z phi theta psi  L1 L2 L3 L4 L5 L6]'   (12 x 1)
%   - x,y,z      : centro (= centro de massa) do disco superior em {0}
%   - phi,theta,psi : Euler ZYX, R = Rz(psi)*Ry(theta)*Rx(phi)
%   - L1..L6     : comprimento de cada perna (coordenada do atuador)
% RESTRICOES: 6 equacoes de fechamento (uma por perna) -> 12-6 = 6 GDL.

o = struct('ts',0.25,'criterio',0.02,'zeta',1.0);
% funcoes usadas dentro dos blocos do Simulink (planejamento etc.)
addpath(fullfile(fileparts(mfilename('fullpath')), 'blocos'));
for k = 1:2:numel(varargin), o.(varargin{k}) = varargin{k+1}; end

%% Geometria (Cap. 2)
par.rb = 0.40;            % raio das ancoragens na base [m]
par.rp = 0.24;            % raio das ancoragens no disco superior [m]
par.ab = deg2rad(20);     % meia abertura de cada par na base
par.ap = deg2rad(10);     % meia abertura de cada par na plataforma
[par.B, par.P] = stewart_geometria(par.rb, par.rp, par.ab, par.ap);
par.e  = [0;0;0.06];      % ferramenta (TCP) em {P}: 6 cm acima do disco
par.Lmin = 0.28*ones(6,1);  % curso minimo de cada perna [m]
par.Lmax = 0.72*ones(6,1);  % curso maximo [m]
par.z_home = 0.42;        % altura do disco na pose de referencia [m]

%% Massas (modelo de figuras simples, v2 p.1)
% Disco superior = cilindro macico (raio rp, espessura hp), inclui a ferramenta.
par.mp = 4.0;                          % [kg] (mesmo valor da 1a parte)
par.hp = 0.02;                         % espessura do disco [m]
Ixx = par.mp*(3*par.rp^2 + par.hp^2)/12;
Izz = par.mp*par.rp^2/2;
par.Ip = diag([Ixx Ixx Izz]);          % tensor de inercia no CM, eixos {P}
% Haste movel de cada atuador: massa equivalente axial (so translada ao
% longo da perna; rotacao da perna e gravidade da perna desprezadas).
par.ma = 0.30;                         % [kg]
par.mu = 8.0;                          % atrito viscoso do atuador [N.s/m]
par.g  = [0;0;-9.81];                  % gravidade em {0} (z para cima)

%% Estabilizacao de Baumgarte (evita deriva numerica de Phi)
% Phi_dd + 2*alfa*Phi_d + beta^2*Phi = 0. Com alfa=beta=0 fica
% exatamente o quadro: Jphi*q_dd = -Jphi_d*q_d.
par.baum_alfa = 20;
par.baum_beta = 20;

%% Controle (torque calculado no espaco das pernas)
par.ctrl.ts       = o.ts;        % tempo de assentamento desejado [s]
par.ctrl.criterio = o.criterio;  % 0.02 (2%) ou 0.05 (5%)
par.ctrl.zeta     = o.zeta;      % amortecimento (1 = critico)
[par.ctrl.Kp, par.ctrl.Kd, par.ctrl.wn] = ...
    stewart_ganhos(par.ctrl.ts, par.ctrl.criterio, par.ctrl.zeta);
% Erro de modelo opcional no controlador (1.0 = modelo perfeito)
par.ctrl.fator_massa = 1.0;
par.Fmax = 400;                  % saturacao de forca do atuador [N]

%% Pose de referencia (home)
par.X_home = [0;0;par.z_home;0;0;0];

%% Trajetoria (parametros constantes do bloco de planejamento)
par.traj = stewart_param_trajetoria('plano', par);
end
