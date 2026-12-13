function testar_stewart()
% TESTAR_STEWART  Verificacoes numericas independentes do modelo.
% Rode na pasta codigo:  addpath('testes'); testar_stewart
% (Funciona em MATLAB e em GNU Octave; nao precisa de Simulink.)
par = parametros_stewart();
tol = 1e-6; nf = 0;
X  = [0.02; -0.015; 0.44; deg2rad(4); deg2rad(-6); deg2rad(12)];
Xd = [0.05; -0.03; 0.02; 0.4; -0.3; 0.6];
Xdd= [0.3; 0.2; -0.1; 1.5; -2.0; 0.8];

% 1) Direta(Inversa(X)) = X
L = stewart_cinematica_inversa(X, [], [], par);
Xr = stewart_cinematica_direta(L, par.X_home, par);
nf = verifica('1 direta(inversa(X)) = X', norm(Xr - X), 1e-9, nf);

% 2) Jacobiano da inversa x diferencas finitas
[~, Ld, Ldd, J] = stewart_cinematica_inversa(X, Xd, Xdd, par);
h = 1e-6; Jn = zeros(6);
for k = 1:6
    dX = zeros(6,1); dX(k) = h;
    Jn(:,k) = (stewart_cinematica_inversa(X+dX,[],[],par) - stewart_cinematica_inversa(X-dX,[],[],par))/(2*h);
end
nf = verifica('2 J (inversa) = dL/dX', norm(J - Jn), 1e-6, nf);
nf = verifica('2b L_d = J*X_d', norm(Ld - J*Xd), 1e-12, nf);

% 3) L_dd por diferencas finitas no tempo
Xt = @(t) X + Xd*t + 0.5*Xdd*t^2;
Xdt = @(t) Xd + Xdd*t;
h = 1e-5;
[~, Ldp] = stewart_cinematica_inversa(Xt(h),  Xdt(h),  Xdd, par);
[~, Ldm] = stewart_cinematica_inversa(Xt(-h), Xdt(-h), Xdd, par);
nf = verifica('3 L_dd = d(L_d)/dt', norm(Ldd - (Ldp - Ldm)/(2*h)), 1e-6, nf);

% 4) Restricoes: Phi = 0, Jphi e Jphi_d*q_d
[q, qd, qdd] = stewart_estado_completo(X, Xd, Xdd, par);
[Phi, Jphi, Jdqd, Phid] = stewart_restricoes(q, qd, par);
nf = verifica('4 Phi(q) = 0', norm(Phi), 1e-12, nf);
nf = verifica('4b Phi_d = Jphi*q_d = 0', norm(Phid), 1e-12, nf);
nf = verifica('4c Phi_dd = Jphi*q_dd + Jphi_d*q_d = 0', norm(Jphi*qdd + Jdqd), 1e-10, nf);
h = 1e-6; Jn = zeros(6,12);
for k = 1:12
    dq = zeros(12,1); dq(k) = h;
    Jn(:,k) = (stewart_restricoes(q+dq, qd, par) - stewart_restricoes(q-dq, qd, par))/(2*h);
end
nf = verifica('4d Jphi = dPhi/dq', norm(Jphi - Jn), 1e-6, nf);
qa = q + 1e-3*randn_fixo(12,1); qda = randn_fixo(12,2);   % ponto fora da restricao
h = 1e-6;
[~, Jp] = stewart_restricoes(qa + h*qda, qda, par);
[~, Jm] = stewart_restricoes(qa - h*qda, qda, par);
[~, ~, Jdqd_a] = stewart_restricoes(qa, qda, par);
nf = verifica('4e Jphi_d*q_d (termo do quadro)', norm(Jdqd_a - (Jp - Jm)/(2*h)*qda), 1e-6, nf);

% 5) H1 + H2 = M_d*q_d - 1/2*d(q_d'*M*q_d)/dq  (Christoffel)
m = stewart_modelo_dinamico(qa, qda, par);
h = 1e-6;
mp = stewart_modelo_dinamico(qa + h*qda, qda, par);
mm = stewart_modelo_dinamico(qa - h*qda, qda, par);
Md = (mp.M - mm.M)/(2*h);
dT = zeros(12,1);
for k = 1:12
    dq = zeros(12,1); dq(k) = h;
    a = stewart_modelo_dinamico(qa+dq, qda, par); b = stewart_modelo_dinamico(qa-dq, qda, par);
    dT(k) = (a.Ec - b.Ec)/(2*h);
end
nf = verifica('5 H1+H2 = Md*qd - dEc/dq', norm(m.H1 + m.H2 - (Md*qda - dT)), 1e-6, nf);

% 6) Dinamica inversa -> direta reproduz q_dd
[F, lam] = stewart_dinamica_inversa(q, qd, qdd, par);
[qdd2, lam2] = stewart_dinamica_direta(q, qd, F, par);
nf = verifica('6 direta(inversa) = q_dd', norm(qdd2 - qdd), 1e-8, nf);
nf = verifica('6b mesmos multiplicadores', norm(lam2 - lam), 1e-6, nf);

% 7) Equilibrio estatico: soma u_i*F_i equilibra o peso
[q0] = stewart_estado_completo(par.X_home, zeros(6,1), zeros(6,1), par);
F0 = stewart_dinamica_inversa(q0, zeros(12,1), zeros(12,1), par);
[~, ~, ~, J0] = stewart_cinematica_inversa(par.X_home, [], [], par);
W = J0.'*F0;   % forca/momento generalizado no disco
nf = verifica('7 estatica: J''*F = [0 0 mp*g 0 0 0]', norm(W - [0;0;par.mp*9.81;0;0;0]), 1e-9, nf);
fprintf('   F estatico por perna = %s N\n', mat2str(F0.', 4));

% 8) Conservacao de energia (F = 0, sem atrito)
p2 = par; p2.mu = 0;
y0 = [q; qd];
f = @(t, y) [y(13:24); stewart_dinamica_direta(y(1:12), y(13:24), zeros(6,1), p2)];
op = odeset('RelTol', 1e-10, 'AbsTol', 1e-12);
[~, Y] = ode45(f, [0 0.15], y0, op);
E = zeros(size(Y,1),1); Pn = E;
for k = 1:size(Y,1)
    mk = stewart_modelo_dinamico(Y(k,1:12).', Y(k,13:24).', p2);
    E(k) = mk.Ec + mk.Ep; Pn(k) = norm(stewart_restricoes(Y(k,1:12).', Y(k,13:24).', p2));
end
nf = verifica('8 energia conservada (F=0, mu=0)', max(abs(E - E(1))), 1e-6, nf);
nf = verifica('8b deriva das restricoes', max(Pn), 1e-8, nf);

% 9) Ganhos automaticos: 2% e 5%
[Kp, Kd, wn, tso] = stewart_ganhos(0.25, 0.02, 1);
nf = verifica('9 ganhos 2%: ts obtido = ts pedido', abs(tso - 0.25), 1e-4, nf);
fprintf('   zeta=1, ts=0.25 s, 2%%: wn=%.3f rad/s  Kp=%.1f  Kd=%.2f\n', wn, Kp, Kd);
[~, ~, wn5] = stewart_ganhos(0.25, 0.05, 1);
fprintf('   zeta=1, ts=0.25 s, 5%%: wn=%.3f rad/s\n', wn5);

if nf == 0, fprintf('\nTODOS OS TESTES PASSARAM.\n'); else, fprintf('\n%d TESTE(S) FALHARAM.\n', nf); end
end

function nf = verifica(nome, erro, tol, nf)
ok = erro <= tol;
fprintf('[%s] %-45s erro = %.2e\n', ternario(ok,' OK ','FALHA'), nome, erro);
if ~ok, nf = nf + 1; end
end
function s = ternario(c, a, b), if c, s = a; else, s = b; end, end
function v = randn_fixo(n, semente)
% pseudo-aleatorio deterministico (igual no MATLAB e no Octave)
v = sin((1:n).'*1.7*semente + 0.3);
end
