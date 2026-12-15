function [a, b, L] = bloco_pernas_3d(q, par)
% ANGULOS DAS PERNAS PARA O DESENHO 3D (Simscape Multibody).
% Cada perna e desenhada como: base B_i -> giro fixo alfa0_i em z ->
% junta de revolucao em z (a_i) -> junta de revolucao em y (b_i) ->
% junta prismatica em z (L_i). Com u_i = s_i/L_i escrito no referencial
% girado de alfa0_i:  a_i = atan2(u_y, u_x) ,  b_i = acos(u_z).
% (alfa0_i = direcao da perna na pose home, entao a_i fica perto de 0 e
% nao ha salto de +-pi.)
%
% ---------------- TEORIA E METODO USADOS ----------------
% TEORIA : geometria das pernas (Cap. 2): direcao u_i = s_i/L_i escrita em
%          angulos de juntas de revolucao para o desenho 3D.
% METODO : atan2/acos analiticos. So visualizacao (nao entra na dinamica).
% ---------------------------------------------------------
q = q(:);
R = bl_rotacao(q(4:6));
a = zeros(6,1); b = zeros(6,1); L = zeros(6,1);
for i = 1:6
    s = q(1:3) + R*par.P(:,i) - par.B(:,i);
    L(i) = sqrt(s.'*s);
    u = s/L(i);
    c0 = cos(par.vis.alfa0(i)); s0 = sin(par.vis.alfa0(i));
    ux =  c0*u(1) + s0*u(2);
    uy = -s0*u(1) + c0*u(2);
    a(i) = atan2(uy, ux);
    b(i) = acos(max(-1, min(1, u(3))));
end
end
