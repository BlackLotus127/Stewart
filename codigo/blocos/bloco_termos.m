function T = bloco_termos(q, dq, ddq, par)
% ANALISE DOS TERMOS: forca de cada perna separada em
% colunas [inercial, centrifugo, Coriolis, gravitacional]  (6 x 4) [N]
%
% ---------------- TEORIA E METODO USADOS ----------------
% TEORIA : analise dos termos da dinamica (Cap. 4; orientacoes do professor):
%          inercial M*q_dd, centrifugo H1 (D_ijj), Coriolis H2 (D_ijk, j~=k),
%          gravitacional G.
% METODO : superposicao (o sistema e linear no lado direito).
% ---------------------------------------------------------
[~, ~, T] = bl_dinamica_inversa(q(:), dq(:), ddq(:), par, 1);
end
