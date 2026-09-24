function ganhos = sintonia_pid(K, tau, theta, plotar)
%SINTONIA_PID  Ganhos do PID a partir do FOPDT (Ziegler-Nichols, Cohen-Coon, SIMC).
%
%   ganhos = sintonia_pid(2.6, 90, 8)
%   m = identificar_fopdt('data/degrau.csv'); sintonia_pid(m.K, m.tau, m.theta)
%
%   Os ganhos seguem a forma paralela usada no firmware (TCC, eq. 2/3):
%       u = Kp e + Ki ∫e dt + Kd de/dt,   Ki = Kp/Ti,  Kd = Kp*Td
%   Simula a resposta ao degrau de referência em malha fechada (Pade 1ª ordem
%   para o atraso) e compara sobressinal e tempo de acomodação.
%   plotar (opcional, padrão true) exige a Control System Toolbox (ou o pacote
%   control do Octave: pkg load control).
%   Equivalente em Python (com simulação de torra completa): tools/tune_pid.py

    if nargin < 4
        plotar = true;
    end

    r = theta / tau;
    metodos = {'ZN PI', 'ZN PID', 'CC PI', 'CC PID', 'SIMC PI'};
    Kc = zeros(1, 5); Ti = zeros(1, 5); Td = zeros(1, 5);
    % Ziegler-Nichols (curva de reação)
    Kc(1) = 0.9 * tau / (K * theta);  Ti(1) = theta / 0.3;
    Kc(2) = 1.2 * tau / (K * theta);  Ti(2) = 2 * theta;  Td(2) = 0.5 * theta;
    % Cohen-Coon
    Kc(3) = (1 / K) * (1 / r) * (0.9 + r / 12);   Ti(3) = theta * (30 + 3 * r) / (9 + 20 * r);
    Kc(4) = (1 / K) * (1 / r) * (4 / 3 + r / 4);  Ti(4) = theta * (32 + 6 * r) / (13 + 8 * r);
    Td(4) = theta * 4 / (11 + 2 * r);
    % SIMC (Skogestad), tau_c = theta
    Kc(5) = tau / (K * 2 * theta);  Ti(5) = min(tau, 8 * theta);

    Kp = Kc; Ki = Kc ./ Ti; Kd = Kc .* Td;
    ganhos = struct('metodo', {metodos}, 'Kp', Kp, 'Ki', Ki, 'Kd', Kd);
    fprintf('%-8s %9s %10s %9s\n', 'método', 'Kp', 'Ki', 'Kd');
    for i = 1:5
        fprintf('%-8s %9.4f %10.5f %9.4f\n', metodos{i}, Kp(i), Ki(i), Kd(i));
    end
    fprintf('Recomendado para começar (SIMC): GAINS;%.4f;%.5f;%.4f  (depois SAVE)\n', Kp(5), Ki(5), Kd(5));

    if plotar && exist('tf', 'file') == 2 && exist('pade', 'file') == 2
        s = tf('s');
        [num, den] = pade(theta, 1);
        G = K * tf(num, den) / (tau * s + 1);
        figure('Name', 'Sintonia PID'); hold on;
        for i = 1:5
            C = Kp(i) + Ki(i) / s + Kd(i) * s / (1 + s * max(Td(i), 1) / 10);
            step(feedback(C * G, 1), 6 * (tau + theta));
        end
        legend(metodos, 'Location', 'southeast'); grid on;
        title(sprintf('Degrau unitário de SP — K=%.2f, \\tau=%.0f s, \\theta=%.1f s', K, tau, theta));
    end
end
