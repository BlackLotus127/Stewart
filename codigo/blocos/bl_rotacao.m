function [R, E, Eb, dE_dth, dE_dpsi, dEb_dphi, dEb_dth] = bl_rotacao(eta)
% Euler ZYX: R = Rz(psi)*Ry(theta)*Rx(phi);  omega = E*eta_d ({0});  omega_P = Eb*eta_d ({P})
%
% ---------------- TEORIA E METODO USADOS ----------------
% TEORIA : orientacao por angulos de Euler ZYX (Cap. 2 - rotacoes elementares
%          e composicao de rotacoes). R = Rz(psi)*Ry(theta)*Rx(phi).
%          Velocidade angular a partir das derivadas dos angulos (Cap. 3):
%          omega = E*eta_d em {0}, omega_P = Eb*eta_d = R'*E*eta_d em {P}.
% METODO : formulas fechadas (analiticas); derivadas de E e Eb em relacao a
%          theta/psi/phi saem prontas para J_d e para os termos D_ijk.
% OBS.   : singularidade da representacao em cos(theta) = 0 (det E = 0).
% ---------------------------------------------------------
ph = eta(1); th = eta(2); ps = eta(3);
cf = cos(ph); sf = sin(ph); ct = cos(th); st = sin(th); cp = cos(ps); sp = sin(ps);
R = [cp*ct, cp*st*sf - sp*cf, cp*st*cf + sp*sf;
     sp*ct, sp*st*sf + cp*cf, sp*st*cf - cp*sf;
     -st,   ct*sf,            ct*cf];
E  = [cp*ct, -sp, 0; sp*ct, cp, 0; -st, 0, 1];
Eb = [1, 0, -st; 0, cf, sf*ct; 0, -sf, cf*ct];
dE_dth   = [-cp*st, 0, 0; -sp*st, 0, 0; -ct, 0, 0];
dE_dpsi  = [-sp*ct, -cp, 0; cp*ct, -sp, 0; 0, 0, 0];
dEb_dphi = [0, 0, 0; 0, -sf, cf*ct; 0, -cf, -sf*ct];
dEb_dth  = [0, 0, -ct; 0, 0, -sf*st; 0, 0, -cf*st];
end
