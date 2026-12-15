function [angU, angS, dmin] = bl_juntas(X, par)
% Limites das juntas passivas e interferencia das pernas (espaco de trabalho, PDF 7.4):
%   angU_i = angulo entre a perna u_i e a normal da base (z de {0})       [rad]
%   angS_i = angulo entre a perna u_i e a normal do disco (R*z)           [rad]
%   dmin   = menor distancia entre os eixos de duas pernas (segmentos B_i -> A_i) [m]
%
% ---------------- TEORIA E METODO USADOS ----------------
% TEORIA : espaco de trabalho (PDF 7.4; orientacoes do professor): alem dos
%          cursos das pernas, limites de angulo das juntas passivas U e S e
%          interferencia (colisao) entre pernas.
% METODO : geometria vetorial direta: angulos por acos de produtos escalares;
%          distancia minima entre segmentos de reta (15 pares de pernas).
% ---------------------------------------------------------
p = X(1:3);
R = bl_rotacao(X(4:6));
A = p + R*par.P;                      % juntas esfericas em {0}
S = A - par.B;                        % s_i
U = S./sqrt(sum(S.^2, 1));            % u_i
angU = acos(min(max(U(3,:), -1), 1)).';
angS = acos(min(max(R(:,3).'*U, -1), 1)).';
dmin = inf;
for i = 1:5
    for j = i+1:6
        dmin = min(dmin, dist_segmentos(par.B(:,i), A(:,i), par.B(:,j), A(:,j)));
    end
end
end

function d = dist_segmentos(p1, q1, p2, q2)
% menor distancia entre os segmentos [p1,q1] e [p2,q2]
d1 = q1 - p1; d2 = q2 - p2; r = p1 - p2;
a = d1.'*d1; e = d2.'*d2; f = d2.'*r; c = d1.'*r; b = d1.'*d2;
den = a*e - b^2;
if den > 1e-14, s = min(max((b*f - c*e)/den, 0), 1); else, s = 0; end
t = (b*s + f)/e;
if t < 0
    t = 0; s = min(max(-c/a, 0), 1);
elseif t > 1
    t = 1; s = min(max((b - c)/a, 0), 1);
end
d = norm(p1 + s*d1 - (p2 + t*d2));
end
