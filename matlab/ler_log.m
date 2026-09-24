function L = ler_log(arquivo)
%LER_LOG  Lê o CSV gravado por tools/serial_logger.py (compatível com MATLAB e Octave).
%
%   L = ler_log('data/degrau60.csv');  plot(L.t, L.bt)
%
%   Retorna uma struct com um campo por coluna. Colunas numéricas viram vetores
%   coluna; colunas de texto (state, event, drop, fault) viram cell arrays.
%   O campo L.t traz o tempo em segundos desde a primeira amostra.

    fid = fopen(arquivo, 'r');
    if fid < 0
        error('Não foi possível abrir %s', arquivo);
    end
    limpeza = onCleanup(@() fclose(fid));

    linha = fgetl(fid);
    while ischar(linha) && (isempty(strtrim(linha)) || linha(1) == '#')
        linha = fgetl(fid);
    end
    nomes = strsplit(strtrim(linha), ',');

    linhas = {};
    while true
        linha = fgetl(fid);
        if ~ischar(linha)
            break;
        end
        if isempty(strtrim(linha)) || linha(1) == '#'
            continue;
        end
        linhas{end + 1} = linha; %#ok<AGROW>
    end

    campos = cellfun(@(s) strsplit(s, ',', 'CollapseDelimiters', false), linhas, ...
                     'UniformOutput', false);
    L = struct();
    for j = 1:numel(nomes)
        v = cellfun(@(c) c{j}, campos, 'UniformOutput', false);
        num = str2double(v);
        texto = isnan(num) & ~cellfun(@isempty, v);
        if any(texto)
            L.(nomes{j}) = v(:);
        else
            L.(nomes{j}) = num(:);
        end
    end
    L.t = (L.t_ms - L.t_ms(1)) / 1000;
end
