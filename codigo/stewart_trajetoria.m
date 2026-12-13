function tr = stewart_trajetoria(tipo, par, opc)
% STEWART_TRAJETORIA  Planejamento sobre plano inclinado, elipsoide ou
% superficie qualquer (v2 p.2) com o referencial da ferramenta (v2 p.3).
%
%   tr = stewart_trajetoria('plano'|'elipsoide'|'livre', par)
%
% Superficie z = f(x,y) ACIMA do disco; a ferramenta (eixo z do disco,
% offset par.e) toca a superficie por baixo.
% Referencial da ferramenta = 3 vetores ortogonais:
%   z_f = normal da superficie       n = (-f_x, -f_y, 1)/||.||
%   x_f = tangente a trajetoria      t = dP/du projetado em n
%   y_f = z_f x x_f                  (produto vetorial)
%   R = [x_f y_f z_f]  (disco e ferramenta tem a mesma orientacao)
% Pose do disco: p = p_TCP - R*e ; eta = Euler ZYX de R.
% Lei temporal (Cap. 5): polinomio de 5a ordem s(t), com repouso no
% inicio e no fim (velocidade e aceleracao nulas).
if nargin < 3, opc = struct(); end
o = struct('T', 4.0, 'espera', 0.5, 'dt', 1e-3);
fn = fieldnames(opc); for k = 1:numel(fn), o.(fn{k}) = opc.(fn{k}); end

S = superficie(tipo, par);
pose_u = @(u) pose_na_trajetoria(u, S, par);

t = (0:o.dt:(o.espera + o.T + o.espera)).';
N = numel(t);
X = zeros(6,N); Xd = X; Xdd = X; P = zeros(3,N); Rf = zeros(3,3,N);
h = 1e-4;
etaAnt = [];
for k = 1:N
    tau = min(max((t(k) - o.espera)/o.T, 0), 1);
    s   = 10*tau^3 - 15*tau^4 + 6*tau^5;
    sd  = (30*tau^2 - 60*tau^3 + 30*tau^4)/o.T;
    sdd = (60*tau - 180*tau^2 + 120*tau^3)/o.T^2;
    [x0, P(:,k), Rf(:,:,k)] = pose_u(s);
    x0 = desenrola(x0, etaAnt); etaAnt = x0(4:6);
    up = min(s + h, 1); um = max(s - h, 0);
    xp = desenrola(pose_u(up), x0(4:6)); xm = desenrola(pose_u(um), x0(4:6));
    if s > h && s < 1 - h
        d1 = (xp - xm)/(2*h);
        d2 = (xp - 2*x0 + xm)/h^2;
    elseif s <= h   % extremos: diferencas unilaterais de 2a ordem
        x2 = desenrola(pose_u(s + 2*h), x0(4:6)); x3 = desenrola(pose_u(s + 3*h), x0(4:6));
        d1 = (-3*x0 + 4*xp - x2)/(2*h);  d2 = (2*x0 - 5*xp + 4*x2 - x3)/h^2;
    else
        x2 = desenrola(pose_u(s - 2*h), x0(4:6)); x3 = desenrola(pose_u(s - 3*h), x0(4:6));
        d1 = (3*x0 - 4*xm + x2)/(2*h);   d2 = (2*x0 - 5*xm + 4*x2 - x3)/h^2;
    end
    X(:,k) = x0; Xd(:,k) = d1*sd; Xdd(:,k) = d2*sd^2 + d1*sdd;
end
tr.tipo = tipo; tr.t = t; tr.X = X; tr.Xd = Xd; tr.Xdd = Xdd;
tr.P_tcp = P; tr.R_ferr = Rf; tr.superficie = S; tr.T = t(end); tr.opc = o;
% Cinematica inversa ao longo da trajetoria (para conferir os cursos)
tr.L = zeros(6,N); tr.Ld = tr.L; tr.Ldd = tr.L;
for k = 1:N
    [tr.L(:,k), tr.Ld(:,k), tr.Ldd(:,k)] = stewart_cinematica_inversa(X(:,k), Xd(:,k), Xdd(:,k), par);
end
tr.dentro_dos_cursos = all(tr.L(:) >= repmat(par.Lmin,N,1) - 1e-12) && ...
                       all(tr.L(:) <= repmat(par.Lmax,N,1) + 1e-12);
end

%% ------------------------------------------------------------------------
function S = superficie(tipo, par)
zt = par.z_home + par.e(3);      % altura do TCP na pose de referencia
S.tipo = tipo;
switch lower(tipo)
    case 'plano'      % plano inclinado de 12 graus em torno de y
        a = deg2rad(12);
        S.f  = @(x,y) zt + tan(a)*x + 0*y;
        S.fx = @(x,y) tan(a) + 0*x;
        S.fy = @(x,y) 0*x;
        S.nome = 'Plano inclinado (12 graus)';
    case 'elipsoide'  % calota inferior de um elipsoide (a,b,c) acima do disco
        A = 0.22; Bq = 0.18; C = 0.12; xc = 0; yc = 0; zc = zt + C;
        g  = @(x,y) sqrt(max(1 - ((x-xc)/A).^2 - ((y-yc)/Bq).^2, 1e-9));
        S.f  = @(x,y) zc - C*g(x,y);
        S.fx = @(x,y) C*(x-xc)/A^2 ./ g(x,y);
        S.fy = @(x,y) C*(y-yc)/Bq^2 ./ g(x,y);
        S.nome = 'Elipsoide (a=0.22, b=0.18, c=0.12 m)';
        S.lim = [xc-0.9*A xc+0.9*A yc-0.9*Bq yc+0.9*Bq];
    case 'livre'      % superficie qualquer (ondulada)
        A = 0.012; kx = 2*pi/0.20; ky = 2*pi/0.24;
        S.f  = @(x,y) zt + A*sin(kx*x).*cos(ky*y) + 0.15*x.*y;
        S.fx = @(x,y) A*kx*cos(kx*x).*cos(ky*y) + 0.15*y;
        S.fy = @(x,y) -A*ky*sin(kx*x).*sin(ky*y) + 0.15*x;
        S.nome = 'Superficie qualquer z = z0 + A sin(kx x)cos(ky y) + 0.15xy';
    otherwise
        error('Tipo de superficie invalido: use plano, elipsoide ou livre.');
end
if ~isfield(S,'lim'), S.lim = [-0.12 0.12 -0.12 0.12]; end
% Caminho no plano xy (curva suave em S): u em [0,1]
S.cx  = @(u) -0.07 + 0.14*u;
S.cy  = @(u)  0.010*sin(2*pi*(u - 0.5));
S.dcx = @(u)  0.14 + 0*u;
S.dcy = @(u)  0.010*2*pi*cos(2*pi*(u - 0.5));
end

function [X, Ptcp, R] = pose_na_trajetoria(u, S, par)
x = S.cx(u); y = S.cy(u);
Ptcp = [x; y; S.f(x,y)];
fx = S.fx(x,y); fy = S.fy(x,y);
n  = [-fx; -fy; 1]/norm([-fx; -fy; 1]);         % normal (z da ferramenta)
dx = S.dcx(u); dy = S.dcy(u);
t  = [dx; dy; fx*dx + fy*dy];                    % dP/du (tangente)
t  = t - n*(n.'*t); t = t/norm(t);               % tangente projetada
b  = cross(n, t);                                % y = z x x
R  = [t b n];
eta = [atan2(R(3,2), R(3,3)); -asin(max(min(R(3,1),1),-1)); atan2(R(2,1), R(1,1))];
X = [Ptcp - R*par.e; eta];
end

function x = desenrola(x, ref)
% mantem os angulos de Euler continuos (evita saltos de 2*pi)
if isempty(ref), return; end
x(4:6) = ref + mod(x(4:6) - ref + pi, 2*pi) - pi;
end
