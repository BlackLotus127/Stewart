function Phi = bloco_restricoes(q, dq, par)
% RESTRICOES: Phi_i = ||s_i|| - L_i, i = 1..6 (devem ficar ~0)
Phi = bl_restricoes(q(:), dq(:), par);
end
