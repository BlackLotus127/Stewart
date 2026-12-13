function F = bloco_controlador(Lref, dLref, ddLref, q, dq, par)
% CONTROLADOR - torque calculado no espaco das pernas:
%   e = Lref - L ,  a = Lref_dd + Kd*e_d + Kp*e
%   aceleracoes do disco pela restricao: Jphi_X*X_dd = -Jphi_d*q_d - Jphi_L*a
%   F = dinamica inversa de Euler-Lagrange com multiplicadores
% Kp e Kd vem de par.ctrl (calculo automatico por ts e criterio 2%/5%).
q = q(:); dq = dq(:);
e  = Lref(:)  - q(7:12);
ed = dLref(:) - dq(7:12);
a  = ddLref(:) + par.ctrl.Kd*ed + par.ctrl.Kp*e;
[~, Jphi, Jphid_qd] = bl_restricoes(q, dq, par);
Xdd = Jphi(:,1:6) \ (-Jphid_qd - Jphi(:,7:12)*a);
F = bl_dinamica_inversa(q, dq, [Xdd; a], par, par.ctrl.fator_massa);
F = min(max(F, -par.Fmax), par.Fmax);
end
