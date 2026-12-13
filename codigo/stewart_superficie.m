function S = stewart_superficie(tp)
% STEWART_SUPERFICIE  Superficie z = f(x,y) para DESENHO (vetorizada).
% As mesmas formulas do bloco de planejamento (blocos/bl_pose_superficie);
% o teste testar_ponte_simulink confere que o TCP fica sobre esta superficie.
switch tp.tipo
    case 1
        S.f = @(x,y) tp.zt + tan(tp.a_plano)*x + 0*y;
        S.nome = 'Plano inclinado (12 graus)';
        S.lim = [-0.12 0.12 -0.12 0.12];
    case 2
        S.f = @(x,y) tp.zc - tp.C*sqrt(max(1 - ((x-tp.xc)/tp.A).^2 - ((y-tp.yc)/tp.B).^2, 1e-9));
        S.nome = sprintf('Elipsoide (a=%.2f, b=%.2f, c=%.2f m)', tp.A, tp.B, tp.C);
        S.lim = [tp.xc-0.9*tp.A tp.xc+0.9*tp.A tp.yc-0.9*tp.B tp.yc+0.9*tp.B];
    otherwise
        S.f = @(x,y) tp.zt + tp.Aw*sin(tp.kx*x).*cos(tp.ky*y) + tp.kxy*x.*y;
        S.nome = 'Superficie qualquer';
        S.lim = [-0.12 0.12 -0.12 0.12];
end
end
