function modelo = identificar_fopdt(arquivo_csv, plotar)
%IDENTIFICAR_FOPDT  Fase 1: modelo FOPDT a partir do ensaio ao degrau.
%
%   modelo = identificar_fopdt('data/degrau60_20260910_101500.csv')
%
%   Lê o CSV gravado por tools/serial_logger.py (--step), localiza o degrau de
%   potência e estima G(s) = K e^(-theta s) / (tau s + 1)  (TCC, eq. 1).
%
%   - Com a System Identification Toolbox: procest com estrutura 'P1D'.
%   - Sem a toolbox (ou no GNU Octave): mínimos quadrados com fminsearch.
%   Também calcula o método dos dois pontos (Smith, 28,3 % e 63,2 %).
%
%   plotar (opcional, padrão true): desenha medido x ajustado.
%   Equivalente em Python: tools/identify_fopdt.py

    if nargin < 2
        plotar = true;
    end

    L = ler_log(arquivo_csv);
    t_all = L.t;
    u_all = L.heater;
    y_all = L.bt;

    i0 = find(abs(diff(u_all)) >= 5, 1) + 1;
    if isempty(i0)
        error('Nenhum degrau de potência encontrado no arquivo.');
    end
    t_step = t_all(i0);
    pre = t_all >= t_step - 10 & t_all < t_step;
    y0 = mean(y_all(pre));
    u0 = mean(u_all(1:i0-1));
    u1 = median(u_all(i0:end));
    du = u1 - u0;

    t = t_all(i0:end) - t_step;
    y = y_all(i0:end);

    % --- Ajuste principal -------------------------------------------------
    if exist('procest', 'file') == 2
        Ts = median(diff(t));
        dados = iddata(y - y0, (u_all(i0:end) - u0), Ts);
        sys = procest(dados, 'P1D');
        K = sys.Kp; tau = sys.Tp1; theta = sys.Td;
        metodo = 'procest P1D';
    else
        resp = @(p, tt) p(1) * du * (1 - exp(-max(tt - p(3), 0) / p(2)));
        custo = @(p) sum((resp(p, t) - (y - y0)).^2) + 1e9 * any(p <= [0 0 -eps]);
        span = y(end) - y0;
        p0 = [span / du, max(t(find(y >= y0 + 0.632 * span, 1)), 5), 5];
        p = fminsearch(custo, p0, optimset('MaxFunEvals', 1e4, 'MaxIter', 1e4));
        K = p(1); tau = p(2); theta = p(3);
        metodo = 'fminsearch (mínimos quadrados)';
    end

    % --- Dois pontos (Smith) ---------------------------------------------
    ym = cummax(y);
    span = ym(end) - y0;
    [yu, iu] = unique(ym);
    t28 = interp1(yu, t(iu), y0 + 0.283 * span);
    t63 = interp1(yu, t(iu), y0 + 0.632 * span);
    tau2 = 1.5 * (t63 - t28);
    theta2 = max(t63 - tau2, 0);

    fprintf('Degrau %.1f%% -> %.1f%% em t = %.0f s, T0 = %.1f °C\n', u0, u1, t_step, y0);
    fprintf('%s: K = %.4f °C/%%  tau = %.1f s  theta = %.1f s\n', metodo, K, tau, theta);
    fprintf('dois pontos: K = %.4f °C/%%  tau = %.1f s  theta = %.1f s\n', span / du, tau2, theta2);
    fprintf('\nComando para o torrador (depois SAVE):\n  MODEL;%.4f;%.1f;%.1f;%.1f\n', K, tau, theta, y0);

    modelo = struct('K', K, 'tau', tau, 'theta', theta, 'Tamb', y0, ...
                    'K2', span / du, 'tau2', tau2, 'theta2', theta2);

    if ~plotar
        return;
    end
    figure('Name', 'Identificação FOPDT');
    plot(t, y, '.', 'Color', [0.4 0.4 0.4]); hold on;
    plot(t, y0 + K * du * (1 - exp(-max(t - theta, 0) / tau)), 'LineWidth', 2);
    plot(t, y0 + (span / du) * du * (1 - exp(-max(t - theta2, 0) / tau2)), '--');
    grid on; xlabel('tempo após o degrau [s]'); ylabel('BT [°C]');
    legend('medido', sprintf('FOPDT (%s)', metodo), 'dois pontos', 'Location', 'southeast');
end
