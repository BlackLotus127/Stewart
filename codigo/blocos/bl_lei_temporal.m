function [s, sd, sdd] = bl_lei_temporal(t, tp)
% Lei temporal s(t) de 0 a 1 (Cap. 5; PDF 7.4; quadro 16/09), com espera
% parada antes e depois. xi = (t - espera)/T em [0,1];  s_d = s'/T ,  s_dd = s''/T^2
%   lei 1 - cubica       s = 3xi^2 - 2xi^3                   (s' = 0 nas pontas)
%   lei 2 - quintica     s = 10xi^3 - 15xi^4 + 6xi^5          (s' = s'' = 0)  [PADRAO]
%   lei 3 - 7a ordem     s = 35xi^4 - 84xi^5 + 70xi^6 - 20xi^7 (s' = s'' = s''' = 0)
%   lei 4 - parabola-reta-parabola (velocidade trapezoidal), xb = tb/T em (0, 1/2]:
%           v = 1/(1 - xb), a = v/xb;  s = a xi^2/2 (xi < xb),  s = v(xi - xb/2),
%           s = 1 - a(1 - xi)^2/2 (xi > 1 - xb)
%
% ---------------- TEORIA E METODO USADOS ----------------
% TEORIA : leis de movimento do Cap. 5 / PDF 7.4: s(xi) = sum a_i xi^i com as
%          condicoes de contorno em xi = 0 e 1 formando um sistema linear nos
%          a_i; parabola-reta-parabola pela area sob a velocidade = 1.
% METODO : polinomios e trechos com coeficientes ja resolvidos (analitico).
% ---------------------------------------------------------
T = tp.T;
xi = min(max((t - tp.espera)/T, 0), 1);
switch tp.lei
    case 1
        s = 3*xi^2 - 2*xi^3;  s1 = 6*xi - 6*xi^2;  s2 = 6 - 12*xi;
    case 3
        s  = 35*xi^4 - 84*xi^5 + 70*xi^6 - 20*xi^7;
        s1 = 140*xi^3 - 420*xi^4 + 420*xi^5 - 140*xi^6;
        s2 = 420*xi^2 - 1680*xi^3 + 2100*xi^4 - 840*xi^5;
    case 4
        xb = tp.tb_frac; v = 1/(1 - xb); a = v/xb;
        if xi < xb
            s = a*xi^2/2;          s1 = a*xi;       s2 = a;
        elseif xi <= 1 - xb
            s = v*(xi - xb/2);     s1 = v;          s2 = 0;
        else
            s = 1 - a*(1 - xi)^2/2; s1 = a*(1 - xi); s2 = -a;
        end
    otherwise
        s  = 10*xi^3 - 15*xi^4 + 6*xi^5;
        s1 = 30*xi^2 - 60*xi^3 + 30*xi^4;
        s2 = 60*xi - 180*xi^2 + 120*xi^3;
end
sd = s1/T; sdd = s2/T^2;
if t < tp.espera || t > tp.espera + T      % parado antes e depois
    sd = 0; sdd = 0;
end
end
