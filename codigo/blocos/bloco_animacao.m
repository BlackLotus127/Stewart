function bloco_animacao(t, q, par)
% ANIMACAO 3D: mostra a plataforma se movendo DURANTE a simulacao, com a
% pose q que sai dos integradores. So desenha (funcao externa
% stewart_animacao_sl); nao participa de nenhuma conta do modelo.
coder.extrinsic('stewart_animacao_sl');
stewart_animacao_sl(t, q, par);
end
