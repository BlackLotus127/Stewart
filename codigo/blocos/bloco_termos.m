function T = bloco_termos(q, dq, ddq, par)
% ANALISE DOS TERMOS: forca de cada perna separada em
% colunas [inercial, centrifugo, Coriolis, gravitacional]  (6 x 4) [N]
[~, ~, T] = bl_dinamica_inversa(q(:), dq(:), ddq(:), par, 1);
end
