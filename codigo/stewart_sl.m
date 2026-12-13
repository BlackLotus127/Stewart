function varargout = stewart_sl(acao, varargin)
% STEWART_SL  Ponte entre os blocos "MATLAB Function" do Simulink e as
% funcoes do modelo. Guarda os parametros em memoria (persistent) para
% nao ler o workspace a cada passo. O InitFcn do modelo chama
%   stewart_sl('init', par)
persistent par
switch acao
    case 'init'
        par = varargin{1};
    case 'ci'          % Cinematica inversa: X, X_d, X_dd -> L, L_d, L_dd
        [varargout{1}, varargout{2}, varargout{3}] = ...
            stewart_cinematica_inversa(varargin{1}, varargin{2}, varargin{3}, par);
    case 'ctrl'        % Controlador: refs + estado -> F
        varargout{1} = stewart_controlador(varargin{1}, varargin{2}, varargin{3}, ...
            varargin{4}, varargin{5}, par);
    case 'din'         % Dinamica direta EL com multiplicadores
        % bloco envia (F, q, dq); a funcao espera (q, qd, F)
        F = varargin{1}; q = varargin{2}; dq = varargin{3};
        [varargout{1}, varargout{2}] = stewart_dinamica_direta(q(:), dq(:), F(:), par);
    case 'termos'      % Decomposicao da forca em inercial/centrifugo/...
        [~, ~, tm] = stewart_dinamica_inversa(varargin{1}, varargin{2}, varargin{3}, par);
        varargout{1} = [tm.inercial, tm.centrifugo, tm.coriolis, tm.atrito, tm.gravitacional];
    case 'phi'
        varargout{1} = stewart_restricoes(varargin{1}, varargin{2}, par);
    otherwise
        error('stewart_sl: acao desconhecida %s', acao);
end
end
