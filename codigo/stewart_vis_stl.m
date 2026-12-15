function [arqS, arqT] = stewart_vis_stl(par)
% STEWART_VIS_STL  Gera os arquivos 3D (STL) que aparecem no Mechanics
% Explorer junto com a plataforma, para a superficie escolhida em par.traj:
%   arqS - a SUPERFICIE da tarefa (placa fina: plano inclinado, calota de
%          elipsoide ou superficie qualquer z = f(x,y))
%   arqT - a TRAJETORIA desejada do TCP sobre ela (fita escura, colada na
%          face de baixo da superficie, onde a ponta da ferramenta encosta)
% Os dois sao solidos FECHADOS (o Simscape exige malha fechada) em metros,
% no referencial do mundo (= base da plataforma). Ficam em tempdir, que
% existe em qualquer PC. Chamado pelo InitFcn do modelo (stewart_init_modelo).
%
% ---------------- TEORIA E METODO USADOS ----------------
% TEORIA : so visualizacao (superficie da tarefa e caminho do TCP).
% METODO : malha triangular fechada gravada em STL.
% ---------------------------------------------------------
tp = par.traj;
nomes = {'plano', 'elipsoide', 'livre'};
pasta = fullfile(tempdir, 'stewart_vis');
if ~exist(pasta, 'dir'), mkdir(pasta); end
arqS = fullfile(pasta, ['superficie_' nomes{tp.tipo} '.stl']);
arqT = fullfile(pasta, ['trajetoria_' nomes{tp.tipo} '.stl']);

%% superficie: placa de espessura h ACIMA de z = f(x,y) (a ferramenta vem de baixo)
h = 0.004; n = 41;
if tp.tipo == 2   % retangulo inscrito na elipse (fora dela a calota nao existe)
    lim = [tp.xc + 0.65*tp.A*[-1 1], tp.yc + 0.65*tp.B*[-1 1]];
else
    lim = [-0.15 0.15 -0.15 0.15];
end
[X, Y] = meshgrid(linspace(lim(1), lim(2), n), linspace(lim(3), lim(4), n));
Z = zsup(X, Y, tp);
T = placa(X, Y, Z, Z + h);
gravar_stl(arqS, T, 'superficie');

%% trajetoria: fita (6 mm x 1.5 mm) seguindo o TCP, logo abaixo da superficie
u = linspace(0, 1, 241);
P = zeros(3, numel(u)); Bv = P; Nv = P;
for k = 1:numel(u)
    [~, P(:,k), R] = bl_pose_superficie(u(k), par);
    Bv(:,k) = R(:,2); Nv(:,k) = R(:,3);   % y da ferramenta (largura), normal (espessura)
end
w = 0.003; e1 = -0.0003; e2 = -0.0018;    % meia largura; faixa de espessura ao longo de -n
C = cat(3, P + w*Bv + e1*Nv, P - w*Bv + e1*Nv, P - w*Bv + e2*Nv, P + w*Bv + e2*Nv);
T = tubo(C);
gravar_stl(arqT, T, 'trajetoria');
end

%% ------------------------------------------------------------------------
function z = zsup(x, y, tp)
% mesma superficie do bloco de planejamento (bl_pose_superficie)
if tp.tipo == 1
    z = tp.zt + tan(tp.a_plano)*x + 0*y;
elseif tp.tipo == 2
    z = tp.zc - tp.C*sqrt(max(1 - ((x - tp.xc)/tp.A).^2 - ((y - tp.yc)/tp.B).^2, 1e-9));
else
    z = tp.zt + tp.Aw*sin(tp.kx*x).*cos(tp.ky*y) + tp.kxy*x.*y;
end
end

function T = placa(X, Y, Zb, Zt)
% solido fechado entre as grades Zb (baixo) e Zt (cima). T: 3 x 3 x ntri
[m, n] = size(X);
vb = @(i,j) [X(i,j); Y(i,j); Zb(i,j)];
vt = @(i,j) [X(i,j); Y(i,j); Zt(i,j)];
T = zeros(3, 3, 0);
for i = 1:m-1
    for j = 1:n-1
        T = cat(3, T, quad(vt(i,j), vt(i,j+1), vt(i+1,j+1), vt(i+1,j), [0;0;1]));
        T = cat(3, T, quad(vb(i,j), vb(i,j+1), vb(i+1,j+1), vb(i+1,j), [0;0;-1]));
    end
end
for j = 1:n-1    % paredes em y = min (i = 1) e y = max (i = m)
    T = cat(3, T, quad(vb(1,j), vb(1,j+1), vt(1,j+1), vt(1,j), [0;-1;0]));
    T = cat(3, T, quad(vb(m,j), vb(m,j+1), vt(m,j+1), vt(m,j), [0;1;0]));
end
for i = 1:m-1    % paredes em x = min (j = 1) e x = max (j = n)
    T = cat(3, T, quad(vb(i,1), vb(i+1,1), vt(i+1,1), vt(i,1), [-1;0;0]));
    T = cat(3, T, quad(vb(i,n), vb(i+1,n), vt(i+1,n), vt(i,n), [1;0;0]));
end
end

function T = tubo(C)
% tubo fechado de secao quadrilatera: C(:,k,c) = canto c da secao k
nk = size(C, 2);
T = zeros(3, 3, 0);
for k = 1:nk-1
    meio = mean(mean(C(:,k:k+1,:), 3), 2);
    for c = 1:4
        d = mod(c, 4) + 1;
        a = C(:,k,c); b = C(:,k+1,c); cc = C(:,k+1,d); dd = C(:,k,d);
        fora = (a + b + cc + dd)/4 - meio;          % para fora do eixo do tubo
        T = cat(3, T, quad(a, b, cc, dd, fora));
    end
end
for k = [1 nk]   % tampas
    s = 1 - 2*(k == 1);
    eixo = s*(mean(C(:,min(k+1,nk),:), 3) - mean(C(:,max(k-1,1),:), 3));
    T = cat(3, T, quad(C(:,k,1), C(:,k,2), C(:,k,3), C(:,k,4), eixo));
end
end

function T = quad(a, b, c, d, fora)
% dois triangulos do quadrilatero abcd, com a normal apontando para "fora"
T = cat(3, [a b c], [a c d]);
for t = 1:2
    v = T(:,:,t);
    if dot(cross(v(:,2) - v(:,1), v(:,3) - v(:,1)), fora) < 0
        T(:,:,t) = v(:, [1 3 2]);
    end
end
end

function gravar_stl(arq, T, nome)
% STL binario (compacto e lido por qualquer versao do Simscape)
fid = fopen(arq, 'w');
if fid < 0, error('Nao foi possivel gravar %s', arq); end
cab = sprintf('stewart %s', nome); cab(end+1:80) = ' ';
fwrite(fid, cab(1:80), 'char');
fwrite(fid, size(T, 3), 'uint32');
for t = 1:size(T, 3)
    v = T(:,:,t);
    nn = cross(v(:,2) - v(:,1), v(:,3) - v(:,1)); nn = nn/max(norm(nn), eps);
    fwrite(fid, [nn; v(:)], 'float32');
    fwrite(fid, 0, 'uint16');
end
fclose(fid);
end
