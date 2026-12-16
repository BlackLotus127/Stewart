function testar_stewart()
% TESTAR_STEWART  Verificacoes numericas das funcoes usadas DENTRO dos
% blocos do Simulink (pasta blocos/): cinematica direta/inversa,
% restricoes, Euler-Lagrange (coeficientes D_ijk), dinamica direta/inversa,
% estatica, energia e ganhos automaticos.
% Rode na pasta codigo:  addpath('testes'); testar_stewart
% (Funciona em MATLAB e em GNU Octave; nao precisa de Simulink.)
%
% ---------------- TEORIA E METODO USADOS ----------------
% TEORIA : verificacoes numericas (PDF 7.3): J por diferencas finitas,
%          Jphi e Jphi_d*q_d, D_ijk, dinamica direta x inversa, estatica,
%          conservacao de energia (Ec + Ep constante sem forca), deriva de Phi,
%          ganhos e a cadeia completa dos blocos.
% METODO : comparacao com diferencas finitas e com resultados analiticos.
% ---------------------------------------------------------
par = parametros_stewart();
nf = 0; z6 = zeros(6,1);
X  = [0.02; -0.015; 0.44; deg2rad(4); deg2rad(-6); deg2rad(12)];
Xd = [0.05; -0.03; 0.02; 0.4; -0.3; 0.6];
Xdd= [0.3; 0.2; -0.1; 1.5; -2.0; 0.8];
ci = @(X) bl_ci(X, z6, z6, par);

% 1) Cinematica direta diferencial (Cap. 3): X_d = J^-1 * L_d recupera X_d
[L, Ld1] = bl_ci(X, Xd, z6, par);
Xdr = bloco_cinematica_direta(X, [z6; Ld1], par);
nf = verifica('1 direta diferencial: J^-1*L_d = X_d', norm(Xdr - Xd), 1e-12, nf);

% 2) Jacobiano da inversa x diferencas finitas
[~, Ld, Ldd, J] = bl_ci(X, Xd, Xdd, par);
h = 1e-6; Jn = zeros(6);
for k = 1:6
    dX = z6; dX(k) = h;
    Jn(:,k) = (ci(X+dX) - ci(X-dX))/(2*h);
end
nf = verifica('2 J (inversa) = dL/dX', norm(J - Jn), 1e-6, nf);
nf = verifica('2b L_d = J*X_d', norm(Ld - J*Xd), 1e-12, nf);

% 3) L_dd por diferencas finitas no tempo
Xt = @(t) X + Xd*t + 0.5*Xdd*t^2;
Xdt = @(t) Xd + Xdd*t;
h = 1e-5;
[~, Ldp] = bl_ci(Xt(h),  Xdt(h),  Xdd, par);
[~, Ldm] = bl_ci(Xt(-h), Xdt(-h), Xdd, par);
nf = verifica('3 L_dd = d(L_d)/dt', norm(Ldd - (Ldp - Ldm)/(2*h)), 1e-6, nf);

% 4) Restricoes: Phi = 0, Jphi e Jphi_d*q_d
q = [X; L]; qd = [Xd; Ld]; qdd = [Xdd; Ldd];
[Phi, Jphi, Jdqd, Phid] = bl_restricoes(q, qd, par);
nf = verifica('4 Phi(q) = 0', norm(Phi), 1e-12, nf);
nf = verifica('4b Phi_d = Jphi*q_d = 0', norm(Phid), 1e-12, nf);
nf = verifica('4c Phi_dd = Jphi*q_dd + Jphi_d*q_d = 0', norm(Jphi*qdd + Jdqd), 1e-10, nf);
h = 1e-6; Jn = zeros(6,12);
for k = 1:12
    dq = zeros(12,1); dq(k) = h;
    Jn(:,k) = (bl_restricoes(q+dq, qd, par) - bl_restricoes(q-dq, qd, par))/(2*h);
end
nf = verifica('4d Jphi = dPhi/dq', norm(Jphi - Jn), 1e-6, nf);
qa = q + 1e-3*randn_fixo(12,1); qda = randn_fixo(12,2);   % ponto fora da restricao
[~, Jp] = bl_restricoes(qa + h*qda, qda, par);
[~, Jm] = bl_restricoes(qa - h*qda, qda, par);
[~, ~, Jdqd_a] = bl_restricoes(qa, qda, par);
nf = verifica('4e Jphi_d*q_d (termo do quadro)', norm(Jdqd_a - (Jp - Jm)/(2*h)*qda), 1e-6, nf);

% 5) H1 + H2 = M_d*q_d - dEc/dq  (coeficientes D_ijk)
[M, H1, H2] = bl_modelo(qa, qda, par, 1);
Mq = @(qq) bl_modelo(qq, qda, par, 1);
Md = (Mq(qa + h*qda) - Mq(qa - h*qda))/(2*h);
dT = zeros(12,1);
for k = 1:12
    dq = zeros(12,1); dq(k) = h;
    dT(k) = (0.5*qda.'*Mq(qa+dq)*qda - 0.5*qda.'*Mq(qa-dq)*qda)/(2*h);
end
nf = verifica('5 H1+H2 = Md*qd - dEc/dq', norm(H1 + H2 - (Md*qda - dT)), 1e-6, nf);

% 6) Dinamica inversa -> direta reproduz q_dd
[F, lam] = bl_dinamica_inversa(q, qd, qdd, par, 1);
[qdd2, lam2] = bloco_dinamica_EL(F, q, qd, par);
nf = verifica('6 direta(inversa) = q_dd', norm(qdd2 - qdd), 1e-8, nf);
nf = verifica('6b mesmos multiplicadores', norm(lam2 - lam), 1e-6, nf);
[F3, lam3] = bloco_dinamica_inversa(X, Xd, Xdd, par);
nf = verifica('6c bloco dinamica inversa', norm(F3 - F) + norm(lam3 - lam), 1e-10, nf);
T = bloco_termos(q, qd, qdd, par);
nf = verifica('6d soma dos termos = F', norm(sum(T,2) - F), 1e-10, nf);

% 5b) G = dEp/dq (diferencas finitas da energia potencial)
[~, ~, ~, Gq] = bl_modelo(qa, qda, par, 1);
Gn = zeros(12,1);
for k = 1:12
    dq = zeros(12,1); dq(k) = h;
    [~, ~, ~, ~, Epp] = bl_modelo(qa+dq, qda, par, 1);
    [~, ~, ~, ~, Epm] = bl_modelo(qa-dq, qda, par, 1);
    Gn(k) = (Epp - Epm)/(2*h);
end
nf = verifica('5b G = dEp/dq', norm(Gq - Gn), 1e-6, nf);
nf = verifica('5c M simetrica e positiva', norm(M - M.') + (min(eig((M+M.')/2)) <= 0), 1e-12, nf);

% 7) Equilibrio estatico (trabalho virtual): J'*F = G_X + J'*G_L
%    (sem as pernas seria J'*F = [0 0 mp*g 0 0 0])
Xh = par.X_home;
F0 = bloco_dinamica_inversa(Xh, z6, z6, par);
[~, ~, ~, J0] = bl_ci(Xh, z6, z6, par);
L0 = bl_ci(Xh, z6, z6, par);
[~, ~, ~, G0] = bl_modelo([Xh; L0], zeros(12,1), par, 1);
nf = verifica('7 estatica: J''*F = G_X + J''*G_L', norm(J0.'*F0 - (G0(1:6) + J0.'*G0(7:12))), 1e-9, nf);
fprintf('   F estatico por perna = %s N (peso total %.2f N)\n', mat2str(F0.', 4), ...
    9.81*(par.mp + 6*(par.mc + par.ma)));

% 8) Conservacao de energia (F = 0; o modelo nao tem atrito)
p2 = par;
f = @(t, y) [y(13:24); bloco_dinamica_EL(z6, y(1:12), y(13:24), p2)];
op = odeset('RelTol', 1e-10, 'AbsTol', 1e-12);
[~, Y] = ode45(f, [0 0.15], [q; qd], op);
E = zeros(size(Y,1),1); Pn = E;
for k = 1:size(Y,1)
    qk = Y(k,1:12).'; qdk = Y(k,13:24).';
    [Mk, ~, ~, ~, Epk] = bl_modelo(qk, qdk, p2, 1);
    E(k) = 0.5*qdk.'*Mk*qdk + Epk;
    Pn(k) = norm(bl_restricoes(qk, qdk, p2));
end
nf = verifica('8 energia conservada (F=0)', max(abs(E - E(1))), 1e-6, nf);
nf = verifica('8b deriva das restricoes', max(Pn), 1e-8, nf);

% 9) Ganhos automaticos: 2% e 5%
c = par.ctrl;
% erro do 2a ordem com esses ganhos (zeta = 1): e(t)/e(0) = (1 + wn t) exp(-wn t)
tt = linspace(0, 2*c.ts, 400001); ee = (1 + c.wn*tt).*exp(-c.wn*tt);
ts_sim = tt(find(ee > c.criterio, 1, 'last') + 1);
nf = verifica('9 ganhos 2%: ts obtido = ts pedido', abs(ts_sim - c.ts), 1e-5, nf);
fprintf('   zeta=1, ts=0.25 s, 2%%: wn=%.3f rad/s  Kp=%.1f  Kd=%.2f\n', c.wn, c.Kp, c.Kd);
p5 = parametros_stewart('criterio', 0.05);
fprintf('   zeta=1, ts=0.25 s, 5%%: wn=%.3f rad/s\n', p5.ctrl.wn);

% 10) Arquivos 3D do Simscape: superficie e trajetoria sao malhas fechadas
%     e a fita da trajetoria passa pelo TCP desejado (na superficie)
for tipo = {'plano', 'elipsoide', 'livre'}
    p3 = par; p3.traj = stewart_param_trajetoria(tipo{1}, par);
    [aS, aT] = stewart_vis_stl(p3);
    [VS, FS] = ler_stl(aS); [VT, FT] = ler_stl(aT);
    [~, Pm] = bl_pose_superficie(0.5, p3);
    dist = min(sqrt(sum((VT - Pm.').^2, 2)));
    nf = verifica(sprintf('10 STL %-9s fechado, fita no TCP', tipo{1}), ...
        abertas(FS) + abertas(FT) + (dist > 0.005), 0, nf);
end

% 10b) Leis de movimento (Cap. 5; PDF 7.4): cubica, quintica, 7a ordem e
%   parabola-reta-parabola. Condicoes de contorno de cada uma (T = 1, sem espera)
tl = struct('T', 1, 'espera', 0, 'lei', 2, 'tb_frac', 0.25);
nomesL = {'cubica', 'quintica', '7a ordem', 'trapezoidal'};
hl = 1e-6;
for lei = 1:4
    tl.lei = lei;
    [s0, sd0, sdd0] = bl_lei_temporal(0, tl);  [s1, sd1, sdd1] = bl_lei_temporal(1, tl);
    err = abs(s0) + abs(s1 - 1) + abs(sd0) + abs(sd1);                 % todas: s e s' nas pontas
    if lei == 2 || lei == 3, err = err + abs(sdd0) + abs(sdd1); end     % quintica e 7a: s'' = 0
    if lei == 3                                                         % 7a: s''' = 0 (dif. finita)
        [~, ~, a1] = bl_lei_temporal(hl, tl); [~, ~, a2] = bl_lei_temporal(1 - hl, tl);
        err = err + abs(a1 - sdd0)/hl/1e3 + abs(a2 - sdd1)/hl/1e3;
    end
    if lei == 4                                                         % continuidade de s e s' em tb
        xb = tl.tb_frac;
        [sa, va] = bl_lei_temporal(xb - hl, tl); [sb, vb] = bl_lei_temporal(xb + hl, tl);
        err = err + abs(sa - sb) + abs(va - vb);
    end
    nf = verifica(sprintf('10b lei %-12s condicoes de contorno', nomesL{lei}), err, 1e-4, nf);
end
s5d  = @(u) 30*u.^2 - 60*u.^3 + 30*u.^4;
s5dd = @(u) 60*u - 180*u.^2 + 120*u.^3;
nf = verifica('10c quintica: picos s_d = 15/8, s_dd = 10/sqrt(3)', ...
    abs(s5d(0.5) - 15/8) + abs(s5dd((3 - sqrt(3))/6) - 10/sqrt(3)), 1e-12, nf);

% 10d) Derivadas ANALITICAS do planejamento (omega pela derivada de R, PDF 7.4)
%   comparadas com a derivada numerica no tempo de X(t) e de X_d(t) do proprio
%   bloco, nas 3 superficies e nas 4 leis (longe dos instantes em que a cubica
%   e a trapezoidal tem salto de aceleracao)
for tipo = {'plano', 'elipsoide', 'livre'}
    e1 = 0; e2 = 0;
    for lei = 1:4
        p3 = par; p3.lei = lei; p3.traj = stewart_param_trajetoria(tipo{1}, p3);
        tp = p3.traj; ht = 1e-5;
        quebras = tp.espera + tp.T*[0, tp.tb_frac, 1 - tp.tb_frac, 1];
        tt = linspace(0.02, tp.Ttotal - 0.02, 97);
        tt = tt(min(abs(tt.' - quebras), [], 2).' > 1e-3);
        for k = 1:numel(tt)
            [~, Xd0, Xdd0] = bloco_planejamento(tt(k), p3);
            [Xp, Xdp] = bloco_planejamento(tt(k) + ht, p3); [Xm, Xdm] = bloco_planejamento(tt(k) - ht, p3);
            e1 = max(e1, norm(Xd0  - (Xp - Xm)/(2*ht)));
            e2 = max(e2, norm(Xdd0 - (Xdp - Xdm)/(2*ht)));
        end
    end
    nf = verifica(sprintf('10d %-9s X_d analitico = dX/dt (4 leis)', tipo{1}), e1, 1e-6, nf);
    nf = verifica(sprintf('10e %-9s X_dd analitico = dX_d/dt (4 leis)', tipo{1}), e2, 1e-5, nf);
end

% 10f) Controlador (PDF 7.2): com o modelo exato a dinamica direta devolve
%      X_dd = a_x = X_ref_dd + Kd*e_d + Kp*e
pc = par; pc.Fmax = 1e9;
Xr = X + [0.003; -0.002; 0.004; 0.01; -0.02; 0.015]; dXr = Xd + 0.1; ddXr = [0.2; -0.1; 0.3; 1; -1; 0.5];
Fc = bloco_controlador(Xr, dXr, ddXr, q, qd, pc);
ddq_c = bloco_dinamica_EL(Fc, q, qd, pc);
ax = ddXr + pc.ctrl.Kd*(dXr - Xd) + pc.ctrl.Kp*(Xr - X);
nf = verifica('10f controlador: X_dd = a_x (PD na pose)', norm(ddq_c(1:6) - ax), 1e-8, nf);

% 10g) Singularidade (PDF 6.3): sigma_min do Jacobiano escalado
sg = bloco_singularidade(q, par);
[~, ~, ~, Jx] = bl_ci(X, z6, z6, par); As = [Jx(:,1:3), Jx(:,4:6)/par.rp];
ev = eig(As.'*As);
nf = verifica('10g sigma_min^2 = menor autovalor de A''A', abs(sg(1)^2 - min(ev)) + abs(sg(3) - cos(X(5))), 1e-10, nf);
sh = bloco_singularidade([par.X_home; z6], par);
fprintf('   home: sigma_min = %.3f, cond = %.2f\n', sh(1), sh(2));

% 10h) Os 5 circuitos (perna 1 com perna j): Psi_j = B_1 + L_1 u_1 + R(P_j - P_1) - B_j - L_j u_j.
%      Com u_i = s_i/|s_i|, vale Psi_j = Phi_j u_j - Phi_1 u_1: Psi = 0 <=> Phi = 0.
%      Conferido num estado FORA das restricoes (comprimentos perturbados).
qp = [X; L + [0.003; -0.002; 0.001; 0.004; -0.001; 0.002]];
Phip = bl_restricoes(qp, zeros(12,1), par);
Rp = bl_rotacao(X(4:6)); errPsi = 0;
up = zeros(3,6);
for i = 1:6, si = X(1:3) + Rp*par.P(:,i) - par.B(:,i); up(:,i) = si/norm(si); end
for j = 2:6
    Psi = par.B(:,1) + qp(7)*up(:,1) + Rp*(par.P(:,j) - par.P(:,1)) - par.B(:,j) - qp(6+j)*up(:,j);
    errPsi = max(errPsi, norm(Psi - (Phip(j)*up(:,j) - Phip(1)*up(:,1))));
end
nf = verifica('10h circuitos: Psi_j = Phi_j u_j - Phi_1 u_1', errPsi, 1e-14, nf);

% 10i) Teste de robustez: com a carga, a planta precisa de mais forca para
%      ficar parada (forca estatica do modelo com o disco mais pesado -> q_dd = 0)
pc = par; pc.carga = 0.4; k = (pc.mp + pc.carga)/pc.mp;
pk = par; pk.mp = par.mp*k; pk.Ip = par.Ip*k;
qh = [par.X_home; bl_ci(par.X_home, z6, z6, par)];
Fk = bl_dinamica_inversa(qh, zeros(12,1), zeros(12,1), pk, 1);
ddk = bloco_dinamica_EL(Fk, qh, zeros(12,1), pc);
F0 = bl_dinamica_inversa(qh, zeros(12,1), zeros(12,1), par, 1);
nf = verifica('10i carga so na planta: estatica com o disco mais pesado', norm(ddk) + (norm(Fk - F0) < 0.1), 1e-10, nf);
fprintf('   carga de %.1f kg: +%.3f N por perna na estatica\n', pc.carga, mean(Fk - F0));

if nf == 0, fprintf('\nTODOS OS TESTES PASSARAM.\n'); else, fprintf('\n%d TESTE(S) FALHARAM.\n', nf); end

% 11) Texto exato de cada bloco do Simulink, ligado como no modelo
fprintf('\n');
testar_ponte_simulink();
end

function nf = verifica(nome, erro, tol, nf)
ok = erro <= tol;
if ok, tag = ' OK '; else, tag = 'FALHA'; nf = nf + 1; end
fprintf('[%s] %-45s erro = %.2e\n', tag, nome, erro);
end
function n = abertas(F)
% arestas que nao sao compartilhadas por exatamente 2 triangulos
E = sort([F(:,[1 2]); F(:,[2 3]); F(:,[3 1])], 2);
[~, ~, j] = unique(E, 'rows');
n = sum(accumarray(j, 1) ~= 2);
end
function [V, F] = ler_stl(arq)
fid = fopen(arq, 'r'); fread(fid, 80, 'char'); nt = fread(fid, 1, 'uint32');
d = fread(fid, [12 nt], '12*float32=>double', 2);   % 12 floats + 2 bytes por triangulo
fclose(fid);
X = reshape(d(4:12, :), 3, []).';
[V, ~, j] = unique(round(X*1e6)/1e6, 'rows');
F = reshape(j, 3, []).';
end
function v = randn_fixo(n, semente)
% pseudo-aleatorio deterministico (igual no MATLAB e no Octave)
v = sin((1:n).'*1.7*semente + 0.3);
end

%% ======================================================================
%% Teste dos blocos do Simulink (antes testes/testar_ponte_simulink.m)
%% ======================================================================
function testar_ponte_simulink()
% TESTAR_PONTE_SIMULINK  Executa o TEXTO EXATO de cada bloco MATLAB Function
% (stewart_codigo_blocos: bloco principal + funcoes locais), fora do
% Simulink e SEM a pasta blocos/ no path, ligado como no modelo:
%   Clock -> Planejamento -> CI -> Controlador -> Dinamica EL -> 2 integradores
% Confere: blocos autocontidos, TCP sobre a superficie, referencial
% ortonormal, cinematica direta = pose integrada, forca do controlador ~
% forca da dinamica inversa, soma dos termos = forca e Phi ~ 0.
% (chamada no fim de testar_stewart)
par = parametros_stewart();
nf = 0;

% grava cada bloco como funcao autocontida numa pasta temporaria
pasta = tempname; mkdir(pasta);
c = stewart_codigo_blocos();
nomes = fieldnames(c);
for k = 1:numel(nomes)
    txt = c.(nomes{k});
    assert(isempty(strfind(txt, 'extrinsic')), 'bloco de conta chama codigo externo');
    nome_fun = regexp(txt, 'function\s+[^=]*=\s*(\w+)', 'tokens', 'once');
    fid = fopen(fullfile(pasta, [nome_fun{1} '.m']), 'w'); fprintf(fid, '%s', txt); fclose(fid);
end
% esconde a pasta blocos/ para garantir que so o texto dos blocos e usado
pb = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'blocos');
rmpath(pb); addpath(pasta); rehash;
limpa = onCleanup(@() restaura(pasta, pb));
fprintf('Blocos autocontidos (sem chamadas externas):\n');
for k = 1:numel(nomes)
    fprintf('   %-20s %5d linhas\n', nomes{k}, numel(strfind(c.(nomes{k}), newline)));
end

for tipo = {'plano', 'elipsoide', 'livre'}
    addpath(pb);       % superficie para desenho (fora dos blocos)
    tr = stewart_trajetoria(tipo{1}, par, struct('T', 1.0, 'espera', 0.2, 'dt', 0.01));
    rmpath(pb); addpath(pasta); rehash;
    par.traj = tr.par_traj; S = tr.superficie;
    tt = linspace(0, par.traj.Ttotal, 121); errS = 0; errR = 0;
    for k = 1:numel(tt)
        X = bloco_planejamento(tt(k), par);
        R = rot(X(4:6)); P = X(1:3) + R*par.e;
        errS = max(errS, abs(P(3) - S.f(P(1), P(2))));
        errR = max(errR, norm(R.'*R - eye(3)));
    end
    nf = verifica(sprintf('%-9s TCP sobre a superficie', tipo{1}), errS, 1e-12, nf);
    nf = verifica(sprintf('%-9s referencial ortonormal', tipo{1}), errR, 1e-12, nf);

    % cadeia dos blocos (RK4, passo do ode4)
    dt = 2e-3; t = (0:dt:par.traj.Ttotal).'; N = numel(t);
    X0 = bloco_planejamento(0, par) + [0;0;-0.004;0;0;0];
    L0 = bloco_cinematica_inversa(X0, zeros(6,1), zeros(6,1), par);
    y = [X0; L0; zeros(12,1); X0];      % + estado da cinematica direta diferencial
    errCD = 0; errF = 0;
    for k = 1:N
        [dy, F, Xr, dXr, ddXr] = passo(t(k), y, par);
        errCD = max(errCD, norm(y(25:30) - y(1:6)));
        if t(k) > 0.6      % depois do transitorio do erro inicial
            errF  = max(errF, norm(F - bloco_dinamica_inversa(Xr, dXr, ddXr, par)));
        end
        if k == N, break; end
        k1 = dy;
        k2 = passo(t(k)+dt/2, y + dt/2*k1, par);
        k3 = passo(t(k)+dt/2, y + dt/2*k2, par);
        k4 = passo(t(k)+dt,   y + dt*k3, par);
        y = y + dt/6*(k1 + 2*k2 + 2*k3 + k4);
    end
    ddq = bloco_dinamica_EL(F, y(1:12), y(13:24), par);
    T = bloco_termos(y(1:12), y(13:24), ddq, par);
    r = bloco_restricoes(y(1:12), y(13:24), ddq, par); Phi = r(1:6);
    % sem estabilizacao (exatamente Jphi*q_dd = -Jphi_d*q_d do quadro) Phi deriva um pouco com a
    % integracao: aqui (T = 1 s, passo 2 ms) fica ~1e-7 m; no Simulink (T = 4 s, 1 ms) ~2e-10 m
    nf = verifica(sprintf('%-9s cin. direta = pose integrada', tipo{1}), errCD, 1e-6, nf);   % difere so pela deriva de Phi
    nf = verifica(sprintf('%-9s F controlador ~ F calculada', tipo{1}), errF, 1e-2, nf);
    nf = verifica(sprintf('%-9s termos = forca aplicada', tipo{1}), norm(sum(T,2) - F), 1e-9, nf);
    nf = verifica(sprintf('%-9s Phi ~ 0 no fim', tipo{1}), norm(Phi), 1e-6, nf);
    nf = verifica(sprintf('%-9s residuos de vel. e acel.', tipo{1}), norm(r(7:18)), 1e-6, nf);
    fprintf('   %-9s erro final das pernas = %.2e m\n', tipo{1}, norm(bloco_cinematica_inversa(bloco_planejamento(t(end), par), zeros(6,1), zeros(6,1), par) - y(7:12)));
end
if nf == 0, fprintf('\nTODOS OS TESTES DOS BLOCOS PASSARAM.\n'); else, error('%d teste(s) falharam.', nf); end
end

function [dy, F, X, dX, ddX] = passo(tt, y, par)
[X, dX, ddX] = bloco_planejamento(tt, par);
q = y(1:12); dq = y(13:24);
F = bloco_controlador(X.', dX.', ddX.', q, dq, par);   % sinais 1-D (linha)
ddq = bloco_dinamica_EL(F, q, dq, par);
dy = [dq; ddq; bloco_cinematica_direta(y(25:30), dq, par)];
end


function R = rot(eta)
% rotacao ZYX (independente dos blocos)
c = cos(eta); s = sin(eta);
Rx = [1 0 0; 0 c(1) -s(1); 0 s(1) c(1)];
Ry = [c(2) 0 s(2); 0 1 0; -s(2) 0 c(2)];
Rz = [c(3) -s(3) 0; s(3) c(3) 0; 0 0 1];
R = Rz*Ry*Rx;
end

function restaura(pasta, pb)
rmpath(pasta); addpath(pb);
end
