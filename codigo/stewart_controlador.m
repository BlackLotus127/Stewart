function [F, info] = stewart_controlador(Lref, Ldref, Lddref, q, qd, par)
% STEWART_CONTROLADOR  Torque calculado (linearizacao por realimentacao)
% no espaco das pernas, usando o proprio modelo de Euler-Lagrange.
%
% 1) Erro em cada perna:  e = L_ref - L ,  e_d = L_d_ref - L_d
% 2) Aceleracao comandada:  a = L_dd_ref + Kd*e_d + Kp*e
% 3) Aceleracao das demais coordenadas pela restricao (quadro):
%       Jphi_X*X_dd + Jphi_L*a = -Jphi_d*q_d   ->  X_dd
% 4) Forcas pela dinamica inversa:  F = DI(q, q_d, [X_dd; a])
% Com modelo perfeito, cada perna segue  e_dd + Kd*e_d + Kp*e = 0,
% cujos Kp, Kd saem de stewart_ganhos (tempo de assentamento, 2%/5%).
q = q(:); qd = qd(:);
e  = Lref(:)  - q(7:12);
ed = Ldref(:) - qd(7:12);
a  = Lddref(:) + par.ctrl.Kd*ed + par.ctrl.Kp*e;
[~, Jphi, Jphid_qd] = stewart_restricoes(q, qd, par);
Xdd = Jphi(:,1:6) \ (-Jphid_qd - Jphi(:,7:12)*a);
[F, ~, termos] = stewart_dinamica_inversa(q, qd, [Xdd; a], par, [], par.ctrl.fator_massa);
F = min(max(F, -par.Fmax), par.Fmax);
info.erro = e; info.termos = termos;
end
