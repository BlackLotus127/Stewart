function msg = stewart_preparar_modelo(recriar)
% STEWART_PREPARAR_MODELO  Carrega o modelo stewart_EL.slx.
%   stewart_preparar_modelo()      -> usa o .slx que ja existe na pasta
%                                     (so cria se ele ainda nao existir)
%   stewart_preparar_modelo(true)  -> recria o .slx a partir do codigo de blocos/
% O .slx pronto e o arquivo oficial do modelo: depois de conferido, ele
% nao e mais gerado de novo (a nao ser pelo botao "Recriar modelo").
persistent tentou3d
if nargin < 1, recriar = false; end
% versao do diagrama: se o .slx foi gerado por uma versao anterior do
% gerador (ex.: sem a superficie no 3D), ele e atualizado uma unica vez
versao = 'stewart_EL v10 (Simscape: plataforma + superficie + trajetoria + referencial da ferramenta)';
pasta = fileparts(mfilename('fullpath'));
arq = fullfile(pasta, 'stewart_EL.slx');
msg = '';
if recriar || ~exist(arq, 'file')
    if bdIsLoaded('stewart_EL'), close_system('stewart_EL', 0); end
    criar_modelo_simulink_stewart(pasta, versao);
    msg = 'Modelo stewart_EL.slx criado a partir do codigo de blocos/.';
else
    info_slx = dir(arq);
    info_blk = dir(fullfile(pasta, 'blocos', '*.m'));
    if any([info_blk.datenum] > info_slx.datenum + 1/24)
        msg = ['Aviso: ha arquivos em blocos/ mais novos que stewart_EL.slx. ' ...
               'Se voce mudou as contas, use "Recriar modelo".'];
    end
end
if ~bdIsLoaded('stewart_EL')
    try
        load_system(arq);
    catch ME
        % ex.: .slx salvo numa versao MAIS NOVA do MATLAB que a deste PC
        warning('stewart:slx', 'Nao foi possivel abrir stewart_EL.slx (%s). Recriando a partir do codigo.', ME.message);
        criar_modelo_simulink_stewart(pasta, versao);
        msg = 'stewart_EL.slx nao abria nesta versao do MATLAB: recriado a partir do codigo de blocos/.';
        load_system(arq);
    end
end
if ~strcmp(get_param('stewart_EL', 'Description'), versao)
    close_system('stewart_EL', 0);
    criar_modelo_simulink_stewart(pasta, versao);
    load_system(arq);
    msg = 'stewart_EL.slx era de uma versao anterior do projeto: atualizado (plataforma 3D, superficie e trajetoria no Simscape).';
end
% modelo salvo sem a plataforma 3D, mas o Simscape Multibody existe aqui:
% monta de novo uma vez para incluir a plataforma
if isempty(tentou3d) && getSimulinkBlockHandle('stewart_EL/Plataforma 3D (Simscape)') <= 0 && exist('sm_lib', 'file') == 4
    tentou3d = true;   % so uma tentativa por sessao
    close_system('stewart_EL', 0);
    criar_modelo_simulink_stewart(pasta, versao);
    load_system(arq);
    if getSimulinkBlockHandle('stewart_EL/Plataforma 3D (Simscape)') > 0
        msg = 'Plataforma 3D (Simscape) adicionada ao stewart_EL.slx.';
    end
end
end
