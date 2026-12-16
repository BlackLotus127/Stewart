function c = stewart_codigo_blocos()
% STEWART_CODIGO_BLOCOS  Texto completo de cada bloco "MATLAB Function".
%
% Cada bloco fica AUTOCONTIDO: o arquivo principal blocos/bloco_<nome>.m
% e as funcoes auxiliares que ele usa (blocos/bl_*.m) sao copiados para
% dentro do bloco como funcoes locais. Assim todas as contas (planejamento,
% cinematica direta e inversa, controle, dinamica direta e inversa) acontecem dentro do Simulink; do
% MATLAB vem apenas a struct de parametros constantes "par".
% O gerador do modelo e os testes usam exatamente este texto.
%
% ---------------- TEORIA E METODO USADOS ----------------
% TEORIA : nenhuma conta propria; copia as funcoes de blocos/ para dentro
%          dos blocos MATLAB Function (toda a teoria roda no Simulink).
% METODO : leitura de texto dos arquivos .m.
% ---------------------------------------------------------
pasta = fullfile(fileparts(mfilename('fullpath')), 'blocos');
nomes = {'planejamento', 'cinematica_inversa', 'controlador', 'dinamica_EL', ...
         'cinematica_direta', 'dinamica_inversa', 'termos', 'restricoes', 'pernas_3d', ...
         'singularidade'};
for k = 1:numel(nomes)
    c.(nomes{k}) = montar(pasta, ['bloco_' nomes{k}]);
end
end

function txt = montar(pasta, principal)
txt = fileread(fullfile(pasta, [principal '.m']));
incluidas = {};
pendentes = dependencias(txt, incluidas);
while ~isempty(pendentes)
    nome = pendentes{1}; pendentes(1) = [];
    if any(strcmp(nome, incluidas)), continue; end
    arq = fullfile(pasta, [nome '.m']);
    if ~exist(arq, 'file'), error('Funcao auxiliar %s nao encontrada em blocos/.', nome); end
    trecho = fileread(arq);
    incluidas{end+1} = nome; %#ok<AGROW>
    txt = sprintf('%s\n%s', strtrim_final(txt), trecho);
    pendentes = [pendentes, dependencias(trecho, incluidas)]; %#ok<AGROW>
end
end

function d = dependencias(txt, ja)
% funcoes bl_* chamadas no texto e que ainda nao estao nele
d = unique(regexp(txt, 'bl_[A-Za-z0-9_]+', 'match'));
locais = regexp(txt, 'function[^\n=]*=\s*(bl_\w+)', 'tokens');
locais = [locais{:}];
d = d(~ismember(d, [ja, locais]));
end

function s = strtrim_final(s)
while ~isempty(s) && any(s(end) == sprintf(' \n\r\t')), s(end) = []; end
s = [s newline];
end
