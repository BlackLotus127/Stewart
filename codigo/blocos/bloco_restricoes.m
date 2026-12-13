function Phi = bloco_restricoes(q, dq, par)
% RESTRICOES: Phi_i = 1/2*(s_i'*s_i - L_i^2), i = 1..6 (devem ficar ~0)
Phi = bl_restricoes(q(:), dq(:), par);
end
