function [R, E, Eb, dE_dth, dE_dpsi, dEb_dphi, dEb_dth] = stewart_rotacao(eta)
% STEWART_ROTACAO  Rotacao ZYX e matrizes de taxas de Euler (Cap. 2 e 3).
%   eta = [phi; theta; psi],  R = Rz(psi)*Ry(theta)*Rx(phi)
%   omega (em {0})  = E  * eta_d
%   omega (em {P})  = Eb * eta_d ,  Eb = R'*E
% Saidas extras: derivadas parciais de E e Eb (usadas em Jphi_d e nos
% simbolos de Christoffel da matriz de massa).
ph = eta(1); th = eta(2); ps = eta(3);
cf = cos(ph); sf = sin(ph); ct = cos(th); st = sin(th); cp = cos(ps); sp = sin(ps);

R = [cp*ct, cp*st*sf - sp*cf, cp*st*cf + sp*sf;
     sp*ct, sp*st*sf + cp*cf, sp*st*cf - cp*sf;
     -st,   ct*sf,            ct*cf];

E  = [cp*ct, -sp, 0;
      sp*ct,  cp, 0;
      -st,    0,  1];

Eb = [1,  0,   -st;
      0,  cf,  sf*ct;
      0, -sf,  cf*ct];

if nargout > 3
    dE_dth  = [-cp*st, 0, 0; -sp*st, 0, 0; -ct, 0, 0];
    dE_dpsi = [-sp*ct, -cp, 0; cp*ct, -sp, 0; 0, 0, 0];
    dEb_dphi = [0, 0, 0; 0, -sf, cf*ct; 0, -cf, -sf*ct];
    dEb_dth  = [0, 0, -ct; 0, 0, -sf*st; 0, 0, -cf*st];
end
end
