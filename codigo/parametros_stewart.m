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
%
% ---------------- TEORIA E METODO USADOS ----------------
% TEORIA : dados do modelo (geometria 6-UPS, massas, inercias de cilindro
%          macico e barra fina - Cap. 4) e ganhos do controlador (PDF 7.1):
%          zeta = 1 -> (1+z)*exp(-z) = criterio, wn = z/ts; Kp = wn^2,
%          Kd = 2*zeta*wn. Mobilidade por Grubler: 6 GDL.
% METODO : ganhos pela resposta ao degrau de 2a ordem amostrada (sem
%          Newton-Raphson).
% ---------------------------------------------------------

o = struct('ts',0.25,'criterio',0.02,'zeta',1.0,'lei',2,'tb',0.25,'carga',0);
% funcoes usadas dentro dos blocos do Simulink (planejamento etc.)
addpath(fullfile(fileparts(mfilename('fullpath')), 'blocos'));
for k = 1:2:numel(varargin), o.(varargin{k}) = varargin{k+1}; end

%% Geometria (Cap. 2)
par.rb = 0.40;            % raio das ancoragens na base [m]
par.rp = 0.24;            % raio das ancoragens no disco superior [m]
par.ab = deg2rad(20);     % meia abertura de cada par na base
par.ap = deg2rad(10);     % meia abertura de cada par na plataforma
[par.B, par.P] = geometria(par.rb, par.rp, par.ab, par.ap);
par.e  = [0;0;0.06];      % ferramenta (TCP) em {P}: 6 cm acima do disco
par.Lmin = 0.28*ones(6,1);  % curso minimo de cada perna [m]
par.Lmax = 0.72*ones(6,1);  % curso maximo [m]
% Juntas passivas e interferencia (espaco de trabalho, PDF 7.4)
par.angU_max = 60*pi/180;   % maior angulo perna x normal da base (junta universal)
par.angS_max = 75*pi/180;   % maior angulo perna x normal do disco (junta esferica)
par.d_min    = 0.05;        % menor distancia entre os eixos de duas pernas [m] (cilindro: diametro 44 mm)
par.z_home = 0.42;        % altura do disco na pose de referencia [m]

%% Massas (modelo de figuras simples, v2 p.1)
% Disco superior = cilindro macico (raio rp, espessura hp), inclui a ferramenta.
par.mp = 4.0;                          % [kg] (mesmo valor da 1a parte)
par.hp = 0.02;                         % espessura do disco [m]
Ixx = par.mp*(3*par.rp^2 + par.hp^2)/12;
Izz = par.mp*par.rp^2/2;
par.Ip = diag([Ixx Ixx Izz]);          % tensor de inercia no CM, eixos {P}
% Cada perna = 2 corpos (barras finas alinhadas com a perna), com massa,
% peso e inercia de giro (a perna gira com a junta universal):
%   cilindro: preso a junta U, comprimento c, CM a kc = c/2 da junta U
%   haste   : presa a junta esferica, comprimento hr, CM a L - kh da junta U
% Giro de cada corpo em torno do proprio eixo: desprezado (barra fina).
c_cil = 0.35; r_cil = 0.022;           % comprimento / raio do cilindro [m]
c_has = 0.35; r_has = 0.012;           % comprimento / raio da haste [m]
par.mc = 0.60;                         % massa do cilindro [kg]
par.ma = 0.30;                         % massa da haste (parte movel do atuador) [kg]
par.kc = c_cil/2;                      % junta U -> CM do cilindro [m]
par.kh = c_has/2;                      % CM da haste -> junta esferica [m]
par.Ic = par.mc*(3*r_cil^2 + c_cil^2)/12;   % inercia transversal no CM [kg m^2]
par.Ih = par.ma*(3*r_has^2 + c_has^2)/12;
par.g  = [0;0;-9.81];                  % gravidade em {0} (z para cima)

%% Controle (torque computado com PD no erro da pose, PDF 7.2)
par.ctrl.ts       = o.ts;        % tempo de assentamento desejado [s]
par.ctrl.criterio = o.criterio;  % 0.02 (2%) ou 0.05 (5%)
par.ctrl.zeta     = o.zeta;      % amortecimento (1 = critico)
[par.ctrl.Kp, par.ctrl.Kd, par.ctrl.wn, par.ctrl.ts_obtido] = ...
    ganhos(par.ctrl.ts, par.ctrl.criterio, par.ctrl.zeta);
% Erro de modelo opcional no controlador (1.0 = modelo perfeito)
par.ctrl.fator_massa = 1.0;
% Teste de robustez: carga [kg] presa ao disco que o CONTROLADOR desconhece.
% So a planta (bloco Dinamica Euler-Lagrange) a enxerga: massa e inercia do
% disco multiplicadas por k = (mp + carga)/mp. 0 = simulacao nominal.
par.carga = o.carga;
par.Fmax = 400;                  % saturacao de forca do atuador [N]

%% Lei de movimento (Cap. 5; PDF 7.4): 1 cubica, 2 quintica (padrao),
%  3 setima ordem, 4 parabola-reta-parabola (tb = fracao tb/T)
par.lei = o.lei; par.tb_frac = o.tb;

%% Pose de referencia (home)
par.X_home = [0;0;par.z_home;0;0;0];

%% Visual 3D no Simscape Multibody (so desenho, nao entra nas contas)
% Cada perna: cilindro fixo na base (comprimento c) + haste presa no disco
% (comprimento r). c + r >= maior L usado e c <= menor L usado.
s0 = par.X_home(1:3) + par.P - par.B;               % pernas na pose home
par.vis.alfa0 = atan2(s0(2,:), s0(1,:));            % azimute de cada perna (home)
par.vis.c = c_cil;  par.vis.r = c_has;              % cilindro / haste [m] (mesmos da dinamica)

%% Trajetoria (parametros constantes do bloco de planejamento)
par.traj = stewart_param_trajetoria('plano', par);
end

%% ---------------- funcoes locais ----------------
function [B, P] = geometria(rb, rp, ab, ap)
% GEOMETRIA  Ancoragens das 6 pernas (Cap. 2).
%   B(:,i): junta universal da perna i na base, em {0}   (fixa)
%   P(:,i): junta esferica da perna i no disco, em {P}   (local)
%
% Base: pares centrados em 0/120/240 graus (+-ab).
% Disco: pares centrados em 60/180/300 graus (+-ap).
% Cada perna liga a ancoragem da base a ancoragem MAIS PROXIMA do disco
% (pares vizinhos), o que deixa as pernas pouco inclinadas e alternando
% o sentido -> correcao pedida no v2 ("pernas muito inclinadas").
aB = [-ab, ab, 2*pi/3-ab, 2*pi/3+ab, 4*pi/3-ab, 4*pi/3+ab];
aP = [pi/3-ap, pi/3+ap, pi-ap, pi+ap, 5*pi/3-ap, 5*pi/3+ap];
aP = aP([6 1 2 3 4 5]);           % perna 1: base -ab  -> disco 300+ap
B = [rb*cos(aB); rb*sin(aB); zeros(1,6)];
P = [rp*cos(aP); rp*sin(aP); zeros(1,6)];
end

function [Kp, Kd, wn, ts_obtido] = ganhos(ts, criterio, zeta)
% GANHOS  Calculo AUTOMATICO dos ganhos (v2 p.3).
%
% Com torque calculado, o erro de cada perna obedece
%     e_dd + Kd*e_d + Kp*e = 0   ->   Kp = wn^2 ,  Kd = 2*zeta*wn
% Dado o tempo de assentamento ts e o criterio (0.02 = 2%, 0.05 = 5%),
% wn e calculado pela resposta ao degrau do 2a ordem: o tempo de
% assentamento escala com 1/wn, entao mede-se t_s para wn = 1 e
% wn = t_s(wn=1)/ts. Vale para zeta < 1, = 1 ou > 1.
% Para zeta = 1 (padrao) o erro e e(t)/e(0) = (1 + wn*t)*exp(-wn*t), e o
% assentamento e o instante z/wn em que (1 + z)*exp(-z) = criterio (PDF 7.1):
% z ~ 5,83 para 2 % e 4,74 para 5 %. O z e lido da resposta amostrada (wn = 1).
if nargin < 2 || isempty(criterio), criterio = 0.02; end
if nargin < 3 || isempty(zeta), zeta = 1; end
t = linspace(0, 60/max(zeta,0.05), 200001);
y = degrau_2a_ordem(t, zeta);              % wn = 1
fora = find(abs(y - 1) > criterio, 1, 'last');
ts1 = t(min(fora + 1, numel(t)));
wn = ts1/ts;
Kp = wn^2;
Kd = 2*zeta*wn;
ts_obtido = ts1/wn;
end

function y = degrau_2a_ordem(t, z)
if abs(z - 1) < 1e-9
    y = 1 - (1 + t).*exp(-t);
elseif z < 1
    wd = sqrt(1 - z^2);
    y = 1 - exp(-z*t).*(cos(wd*t) + z/wd*sin(wd*t));
else
    r = sqrt(z^2 - 1); s1 = -z + r; s2 = -z - r;
    y = 1 + (s2*exp(s1*t) - s1*exp(s2*t))/(s1 - s2);
end
end
