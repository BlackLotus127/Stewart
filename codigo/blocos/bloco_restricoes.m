function r = bloco_restricoes(q, dq, ddq, par)
% RESIDUOS DE FECHAMENTO (devem ficar ~0), r = [r_p ; r_v ; r_a] (18 x 1):
%   posicao     r_p = Phi,  Phi_i = ||s_i|| - L_i            [m]
%   velocidade  r_v = Jphi*q_d                               [m/s]
%   aceleracao  r_a = Jphi*q_dd + Jphi_d*q_d                 [m/s^2]
%
% ---------------- TEORIA E METODO USADOS ----------------
% TEORIA : verificacao das restricoes de fechamento (PDF 7.3; quadro):
%          Phi = 0, Phi_d = Jphi*q_d = 0, Phi_dd = Jphi*q_dd + Jphi_d*q_d = 0.
% METODO : avaliacao direta (bl_restricoes); so monitora, nao corrige.
% ---------------------------------------------------------
[Phi, Jphi, Jphid_qd] = bl_restricoes(q(:), dq(:), par);
r = [Phi; Jphi*dq(:); Jphi*ddq(:) + Jphid_qd];
end
