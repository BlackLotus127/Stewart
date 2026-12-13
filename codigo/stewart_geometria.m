function [B, P] = stewart_geometria(rb, rp, ab, ap)
% STEWART_GEOMETRIA  Ancoragens das 6 pernas (Cap. 2).
%   B(:,i): junta universal da perna i na base, em {0}   (fixa)
%   P(:,i): junta esferica da perna i no disco, em {P}   (local)
%
% Base: pares centrados em 0/120/240 graus (+-ab).
% Disco: pares centrados em 60/180/300 graus (+-ap).
% Cada perna liga a ancoragem da base a ancoragem MAIS PROXIMA do disco
% (pares vizinhos), o que deixa as pernas pouco inclinadas e alternando
% o sentido -> correcao pedida no v2 ("pernas muito inclinadas").
aB = [-ab, ab, 2*pi/3-ab, 2*pi/3+ab, 4*pi/3-ab, 4*pi/3+ab];
aP = [pi/3-ap, pi/3+ap, pi-ap, pi+ap, 5*pi/3-ap, 5*pi/3+ap];
aP = aP([6 1 2 3 4 5]);           % perna 1: base -ab  -> disco 300+ap
B = [rb*cos(aB); rb*sin(aB); zeros(1,6)];
P = [rp*cos(aP); rp*sin(aP); zeros(1,6)];
end
