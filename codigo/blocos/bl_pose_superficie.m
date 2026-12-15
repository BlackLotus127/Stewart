function [X, Ptcp, R] = bl_pose_superficie(u, par)
% Pose do disco no parametro u (0..1) do caminho sobre a superficie z = f(x,y).
% Referencial da ferramenta (v2 p.3): z_f = normal, x_f = tangente, y_f = z_f x x_f
%
% ---------------- TEORIA E METODO USADOS ----------------
% TEORIA : referencial da ferramenta (PDF 2.2; orientacoes do professor):
%          z_f = normal da superficie, x_f = tangente ao caminho,
%          y_f = z_f x x_f; matriz de rotacao montada com esses eixos (Cap. 2)
%          e convertida para Euler ZYX (pose X do disco).
% METODO : formulas analiticas da superficie z = f(x,y) e de sua normal.
% ---------------------------------------------------------
tp = par.traj;
x  = tp.x0 + tp.Lx*u;
y  = tp.Ay*sin(2*pi*(u - 0.5));
dx = tp.Lx;
dy = tp.Ay*2*pi*cos(2*pi*(u - 0.5));
if tp.tipo == 1            % plano inclinado
    f  = tp.zt + tan(tp.a_plano)*x;
    fx = tan(tp.a_plano);
    fy = 0;
elseif tp.tipo == 2        % elipsoide (calota inferior)
    g  = sqrt(max(1 - ((x - tp.xc)/tp.A)^2 - ((y - tp.yc)/tp.B)^2, 1e-9));
    f  = tp.zc - tp.C*g;
    fx = tp.C*(x - tp.xc)/tp.A^2/g;
    fy = tp.C*(y - tp.yc)/tp.B^2/g;
else                       % superficie qualquer
    f  = tp.zt + tp.Aw*sin(tp.kx*x)*cos(tp.ky*y) + tp.kxy*x*y;
    fx = tp.Aw*tp.kx*cos(tp.kx*x)*cos(tp.ky*y) + tp.kxy*y;
    fy = -tp.Aw*tp.ky*sin(tp.kx*x)*sin(tp.ky*y) + tp.kxy*x;
end
Ptcp = [x; y; f];
n = [-fx; -fy; 1]; n = n/sqrt(n.'*n);            % normal  -> z da ferramenta
t = [dx; dy; fx*dx + fy*dy];                      % dP/du   -> tangente
t = t - n*(n.'*t); t = t/sqrt(t.'*t);             % tangente projetada -> x
b = cross(n, t);                                  % y = z x x
R = [t b n];
eta = [atan2(R(3,2), R(3,3)); -asin(max(min(R(3,1), 1), -1)); atan2(R(2,1), R(1,1))];
X = [Ptcp - R*par.e; eta];
end
