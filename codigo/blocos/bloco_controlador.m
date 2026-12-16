function F = bloco_controlador(Xref, dXref, ddXref, q, dq, par)
% CONTROLADOR - torque calculado da Stewart (PDF 7.2), com PD no erro da POSE
% do disco (ferramenta fixa no disco):
%   e = X_ref - X ,  e_d = X_ref_d - X_d          (angulos continuos)
%   a_x = X_ref_dd + Kd*e_d + Kp*e
%   aceleracao compativel com as restricoes:  y_c_dd = [a_x ; G_s*a_x + G_s_d*X_d]
%     (de Jphi*q_dd + Jphi_d*q_d = 0 com Jphi = [G_s , -I]:  L_dd = G_s*a_x + Jphi_d*q_d)
%   F = dinamica inversa de Euler-Lagrange com multiplicadores no estado atual,
%       b = M*y_c_dd + H1 + H2 + G  ->  [S , -Jphi'][F ; lambda] = b
%       (o mesmo que G_s'*F = N'*b com N = [I ; G_s], PDF 5.6)
% Com o modelo ideal, X_dd = a_x e  e_dd + Kd*e_d + Kp*e = 0.
%
% ---------------- TEORIA E METODO USADOS ----------------
% TEORIA : controle por torque computado (PDF 7.1 e 7.2; quadro 04/11):
%          dinamica do erro de 2a ordem com Kp = wn^2, Kd = 2*zeta*wn;
%          restricao em aceleracao do quadro (09/11 e 11/11) e dinamica
%          inversa de Euler-Lagrange (Cap. 4).
% METODO : lei de controle linear + sistema linear da dinamica inversa ('\').
%          X e X_d sao os estados integrados (q, q_d), como no diagrama.
% ---------------------------------------------------------
q = q(:); dq = dq(:);
e = Xref(:) - q(1:6);
e(4:6) = atan2(sin(e(4:6)), cos(e(4:6)));          % angulos continuos
ed = dXref(:) - dq(1:6);
ax = ddXref(:) + par.ctrl.Kd*ed + par.ctrl.Kp*e;
[~, Jphi, Jphid_qd] = bl_restricoes(q, dq, par);
Ldd = Jphi(:,1:6)*ax + Jphid_qd;                    % G_s*a_x + G_s_d*X_d
F = bl_dinamica_inversa(q, dq, [ax; Ldd], par, par.ctrl.fator_massa);
F = min(max(F, -par.Fmax), par.Fmax);
end
