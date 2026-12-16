function [X, Ptcp, R, p_u, p_uu, w_u, w_uu] = bl_pose_superficie(u, par)
% Pose do disco no parametro u (0..1) do caminho sobre a superficie z = f(x,y),
% e suas derivadas ANALITICAS em u (para a regra da cadeia no planejamento).
% Referencial da ferramenta (PDF 2.2): z_f = normal, x_f = tangente, y_f = z_f x x_f
%   R = [x_f y_f z_f] ,  p = P_tcp - R*e
%   p_u = dp/du , p_uu = d2p/du2
%   w_u : velocidade angular por unidade de u,  [w_u]x = R'*R^T  (R' = dR/du)
%   w_uu = d(w_u)/du = vee(R''*R^T)  (R'*R'^T e simetrica e nao entra)
%
% ---------------- TEORIA E METODO USADOS ----------------
% TEORIA : referencial da ferramenta (PDF 2.2 e 7.4; orientacoes do professor):
%          normal e tangente da superficie, R montada com os eixos (Cap. 2) e
%          convertida para Euler ZYX. "Derive R(t) para obter velocidade e
%          aceleracao angulares" (PDF 7.4): [omega]x = R_d*R^T (Cap. 3).
% METODO : derivadas analiticas (regra da cadeia) da superficie, do caminho,
%          dos vetores normalizados e de R. Sem diferencas finitas.
% ---------------------------------------------------------
tp = par.traj;
w2 = 2*pi;
x  = tp.x0 + tp.Lx*u;
y  = tp.Ay*sin(w2*(u - 0.5));
x1 = tp.Lx;                              % derivadas do caminho em u (x'' = x''' = 0)
y1 = tp.Ay*w2*cos(w2*(u - 0.5));
y2 = -tp.Ay*w2^2*sin(w2*(u - 0.5));
y3 = -tp.Ay*w2^3*cos(w2*(u - 0.5));
% superficie: f e derivadas parciais ate 3a ordem
[f, fx, fy, fxx, fxy, fyy, fxxx, fxxy, fxyy, fyyy] = superficie(x, y, tp);
% ponto do TCP e derivadas em u
F1 = fx*x1 + fy*y1;
F2 = fxx*x1^2 + 2*fxy*x1*y1 + fyy*y1^2 + fy*y2;
F3 = fxxx*x1^3 + 3*fxxy*x1^2*y1 + 3*fxyy*x1*y1^2 + fyyy*y1^3 ...
     + 3*fxy*x1*y2 + 3*fyy*y1*y2 + fy*y3;
Ptcp = [x; y; f];
P1 = [x1; y1; F1]; P2 = [0; y2; F2]; P3 = [0; y3; F3];
% normal (z da ferramenta): m = [-fx; -fy; 1]
fx1 = fxx*x1 + fxy*y1;            fy1 = fxy*x1 + fyy*y1;
fx2 = (fxxx*x1 + fxxy*y1)*x1 + (fxxy*x1 + fxyy*y1)*y1 + fxy*y2;
fy2 = (fxxy*x1 + fxyy*y1)*x1 + (fxyy*x1 + fyyy*y1)*y1 + fyy*y2;
[n, n1, n2] = normaliza([-fx; -fy; 1], [-fx1; -fy1; 0], [-fx2; -fy2; 0]);
% tangente projetada no plano normal (x da ferramenta): w = P' - n*(n'*P')
c0 = n.'*P1; c1 = n1.'*P1 + n.'*P2; c2 = n2.'*P1 + 2*n1.'*P2 + n.'*P3;
wv0 = P1 - n*c0;
wv1 = P2 - n1*c0 - n*c1;
wv2 = P3 - n2*c0 - 2*n1*c1 - n*c2;
[t, t1, t2] = normaliza(wv0, wv1, wv2);
% y = z x x
b  = cross(n, t);
b1 = cross(n1, t) + cross(n, t1);
b2 = cross(n2, t) + 2*cross(n1, t1) + cross(n, t2);
R = [t b n]; R1 = [t1 b1 n1]; R2 = [t2 b2 n2];
eta = [atan2(R(3,2), R(3,3)); -asin(max(min(R(3,1), 1), -1)); atan2(R(2,1), R(1,1))];
X = [Ptcp - R*par.e; eta];
p_u  = P1 - R1*par.e;
p_uu = P2 - R2*par.e;
w_u  = vee(R1*R.');
w_uu = vee(R2*R.');
end

function [v, v1, v2] = normaliza(a, a1, a2)
% v = a/|a| e derivadas:  a = r v -> a' = r'v + r v' ;  a'' = r''v + 2r'v' + r v''
r  = sqrt(a.'*a);  v = a/r;
r1 = v.'*a1;
r2 = (a1.'*a1 + a.'*a2)/r - r1^2/r;
v1 = (a1 - v*r1)/r;
v2 = (a2 - 2*v1*r1 - v*r2)/r;
end

function w = vee(A)
% vetor da parte antissimetrica:  [w]x = (A - A^T)/2
w = 0.5*[A(3,2) - A(2,3); A(1,3) - A(3,1); A(2,1) - A(1,2)];
end

function [f, fx, fy, fxx, fxy, fyy, fxxx, fxxy, fxyy, fyyy] = superficie(x, y, tp)
if tp.tipo == 1            % plano inclinado: f = zt + tan(a)*x
    f = tp.zt + tan(tp.a_plano)*x; fx = tan(tp.a_plano); fy = 0;
    fxx = 0; fxy = 0; fyy = 0; fxxx = 0; fxxy = 0; fxyy = 0; fyyy = 0;
elseif tp.tipo == 2        % elipsoide (calota inferior): f = zc - C*sqrt(h)
    X = (x - tp.xc)/tp.A; Y = (y - tp.yc)/tp.B;
    h = max(1 - X^2 - Y^2, 1e-9);
    hx = -2*X/tp.A; hy = -2*Y/tp.B; hxx = -2/tp.A^2; hyy = -2/tp.B^2;   % h_xy = 0, 3as = 0
    g   = sqrt(h);
    gx  = 0.5*hx/g;                          gy  = 0.5*hy/g;
    gxx = -0.25*hx^2/h^1.5 + 0.5*hxx/g;      gyy = -0.25*hy^2/h^1.5 + 0.5*hyy/g;
    gxy = -0.25*hx*hy/h^1.5;
    gxxx = 0.375*hx^3/h^2.5 - 0.75*hx*hxx/h^1.5;
    gxxy = 0.375*hx^2*hy/h^2.5 - 0.25*hxx*hy/h^1.5;
    gxyy = 0.375*hx*hy^2/h^2.5 - 0.25*hx*hyy/h^1.5;
    gyyy = 0.375*hy^3/h^2.5 - 0.75*hy*hyy/h^1.5;
    f = tp.zc - tp.C*g;
    fx = -tp.C*gx; fy = -tp.C*gy; fxx = -tp.C*gxx; fxy = -tp.C*gxy; fyy = -tp.C*gyy;
    fxxx = -tp.C*gxxx; fxxy = -tp.C*gxxy; fxyy = -tp.C*gxyy; fyyy = -tp.C*gyyy;
else                       % superficie qualquer: f = zt + Aw sin(kx x) cos(ky y) + kxy x y
    A = tp.Aw; kx = tp.kx; ky = tp.ky;
    sx = sin(kx*x); cx = cos(kx*x); sy = sin(ky*y); cy = cos(ky*y);
    f   = tp.zt + A*sx*cy + tp.kxy*x*y;
    fx  =  A*kx*cx*cy + tp.kxy*y;          fy  = -A*ky*sx*sy + tp.kxy*x;
    fxx = -A*kx^2*sx*cy;  fxy = -A*kx*ky*cx*sy + tp.kxy;  fyy = -A*ky^2*sx*cy;
    fxxx = -A*kx^3*cx*cy; fxxy =  A*kx^2*ky*sx*sy;
    fxyy = -A*kx*ky^2*cx*cy; fyyy = A*ky^3*sx*sy;
end
end
