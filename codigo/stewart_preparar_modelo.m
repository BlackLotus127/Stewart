function stewart_preparar_modelo()
% STEWART_PREPARAR_MODELO  Garante que stewart_EL.slx existe, esta
% atualizado com o codigo de blocos/ e esta carregado.
pasta = fileparts(mfilename('fullpath'));
info_slx = dir(fullfile(pasta, 'stewart_EL.slx'));
info_ger = [dir(fullfile(pasta, 'criar_modelo_simulink_stewart.m')); dir(fullfile(pasta, 'stewart_codigo_blocos.m')); ...
            dir(fullfile(pasta, 'blocos', '*.m'))];
if isempty(info_slx) || any([info_ger.datenum] > info_slx.datenum)
    if bdIsLoaded('stewart_EL'), close_system('stewart_EL', 0); end
    criar_modelo_simulink_stewart(pasta);
end
if ~bdIsLoaded('stewart_EL'), load_system(fullfile(pasta, 'stewart_EL.slx')); end
end
