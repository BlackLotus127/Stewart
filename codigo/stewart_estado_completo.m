function [q, qd, qdd] = stewart_estado_completo(X, Xd, Xdd, par)
% STEWART_ESTADO_COMPLETO  Pose do disco (6) -> coordenadas generalizadas (12).
%   q = [X ; L], com L, L_d, L_dd vindos da cinematica inversa, de modo
%   que Phi = 0, Phi_d = 0 e Phi_dd = 0 sao satisfeitas.
[L, Ld, Ldd] = stewart_cinematica_inversa(X, Xd, Xdd, par);
q   = [X(:);   L];
qd  = [Xd(:);  Ld];
qdd = [Xdd(:); Ldd];
end
