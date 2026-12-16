function tp = stewart_param_trajetoria(tipo, par, opc)
% STEWART_PARAM_TRAJETORIA  Parametros CONSTANTES do planejamento, usados
% pelo bloco "Planejamento de Trajetoria" dentro do Simulink.
%   tipo: 'plano' | 'elipsoide' | 'livre'
%   opc.T (duracao do movimento, s), opc.espera (parado antes/depois, s)
%   opc.lei : 'cubica' | 'quintica' (padrao) | 'setima' | 'trapezoidal' (ou 1..4)
%   opc.tb  : fracao tb/T da aceleracao na parabola-reta-parabola (padrao 0.25)
% Todos os campos existem para os tres tipos (exigencia do Simulink:
% a struct de parametros tem formato fixo).
%
% ---------------- TEORIA E METODO USADOS ----------------
% TEORIA : parametros das superficies da tarefa (plano inclinado, elipsoide,
%          superficie qualquer) e da lei temporal (Cap. 5; PDF 7.4): cubica,
%          quintica (padrao), 7a ordem ou parabola-reta-parabola.
% METODO : so constantes (struct de formato fixo para o Simulink).
% ---------------------------------------------------------
if nargin < 3, opc = struct(); end
tp.T = 4.0; tp.espera = 0.5;
if isfield(opc, 'T'), tp.T = opc.T; end
if isfield(opc, 'espera'), tp.espera = opc.espera; end
tp.lei = 2; tp.tb_frac = 0.25;          % lei temporal (2 = quintica) e tb/T
% a lei vem de par (parametros_stewart / app) e pode ser trocada por opc
if isfield(par, 'lei') && ~isfield(opc, 'lei'), opc.lei = par.lei; end
if isfield(par, 'tb_frac') && ~isfield(opc, 'tb'), opc.tb = par.tb_frac; end
if isfield(opc, 'lei')
    if ischar(opc.lei)
        tp.lei = find(strcmpi(opc.lei, {'cubica', 'quintica', 'setima', 'trapezoidal'}));
        if isempty(tp.lei), error('Lei invalida: cubica, quintica, setima ou trapezoidal.'); end
    else
        tp.lei = opc.lei;
    end
end
if isfield(opc, 'tb'), tp.tb_frac = min(max(opc.tb, 0.01), 0.5); end
switch lower(tipo)
    case 'plano',     tp.tipo = 1;
    case 'elipsoide', tp.tipo = 2;
    case 'livre',     tp.tipo = 3;
    otherwise, error('Superficie invalida: use plano, elipsoide ou livre.');
end
tp.Ttotal = tp.T + 2*tp.espera;
tp.zt = par.z_home + par.e(3);          % altura do TCP na pose de referencia
% plano inclinado
tp.a_plano = 12*pi/180;
% elipsoide (calota inferior, acima do disco)
tp.A = 0.22; tp.B = 0.18; tp.C = 0.12; tp.xc = 0; tp.yc = 0; tp.zc = tp.zt + tp.C;
% superficie qualquer: z = zt + Aw*sin(kx*x)*cos(ky*y) + kxy*x*y
tp.Aw = 0.012; tp.kx = 2*pi/0.20; tp.ky = 2*pi/0.24; tp.kxy = 0.15;
% caminho no plano xy (curva em S): x = x0 + Lx*u ; y = Ay*sin(2*pi*(u-0.5))
tp.x0 = -0.10; tp.Lx = 0.20; tp.Ay = 0.025;
end
