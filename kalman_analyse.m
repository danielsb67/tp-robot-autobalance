%**************************************************************************
% Partie 4 : analyse du bruit IMU (4.1) et simulation hors ligne
%            filtre de Kalman vs filtre complementaire (4.2, Q11-Q12)
% Entree : data.csv ecrit par tools/capture_serial.py (IMU_noise.ino)
%          valeurs separees par des espaces, alternance psi_acc psi_gyro
%          psi_acc [deg], psi_gyro = vitesse gyro [deg/s] (biais NON retire)
%          Si data.csv est absent : donnees SIMULEES (bruit du datasheet),
%          signalees dans les titres et dans le nom des PNG (suffixe _simule).
% Sortie : figures PNG dans figures_partie4/ (fenetres fermees apres sauvegarde)
% Aucune toolbox necessaire.
%**************************************************************************
clear; clc; close all;
set(groot, 'defaultFigurePosition', [100 100 1000 700]);   % taille des PNG exportes

%% Parametres
filename = 'data.csv';
Ts       = 0.01;      % periode d'echantillonnage [s] (TIMER1 du robot)
alpha_cf = 0.98;      % filtre complementaire (imu.h)
BW_gyro  = 256;       % bande passante du DLPF gyro [Hz] (DLPF_CFG = 0 par defaut dans initialize())
ND_gyro  = 0.005;     % densite de bruit gyro du datasheet [deg/s/sqrt(Hz)] (MPU-6000 datasheet p.12)
ND_acc   = 400e-6;    % densite de bruit accelero du datasheet [g/sqrt(Hz)] (p.13)
BW_acc   = 260;       % bande passante du DLPF accelero [Hz]
Q_bias   = 0.003;     % bruit de process sur le biais (pas mesurable directement : a regler)

dossier_fig = fullfile(fileparts(mfilename('fullpath')), 'figures_partie4');
if ~exist(dossier_fig, 'dir'), mkdir(dossier_fig); end

s_gyro_ds = ND_gyro * sqrt(BW_gyro);                 % ecart-type gyro attendu [deg/s]
s_acc_ds  = atan(ND_acc * sqrt(BW_acc)) * 180/pi;    % ecart-type psi_acc attendu [deg]

%% Lecture ou simulation si pas de data.csv
simu = ~exist(filename, 'file');
if ~simu
    fid = fopen(filename);
    A = textscan(fid, '%f');
    fclose(fid);
    v = A{1};
    v = v(1:2*floor(length(v)/2));
    psi_acc  = v(1:2:end);
    psi_gyro = v(2:2:end);
    suffixe = '';
else
    warning('data.csv absent : donnees SIMULEES (bruit blanc du datasheet, biais gyro arbitraire 0.5 deg/s)');
    rng(0);
    N = 30000;                                       % 5 min a 100 Hz, comme IMU_noise.ino
    psi_acc  = 0.3 + s_acc_ds  * randn(N, 1);
    psi_gyro = 0.5 + s_gyro_ds * randn(N, 1);
    suffixe = ' (DONNEES SIMULEES)';
end
N = length(psi_acc);
t = (0:N-1)' * Ts;
fprintf('%d points, soit %.1f s d''enregistrement%s\n', N, N*Ts, suffixe);

%% 4.1 : statistiques
m_acc  = mean(psi_acc);   s_acc  = std(psi_acc);   var_acc  = s_acc^2;
m_gyro = mean(psi_gyro);  s_gyro = std(psi_gyro);  var_gyro = s_gyro^2;
fprintf('\n--- 4.1 Caracterisation du bruit ---\n');
fprintf('psi_acc  : moyenne = %8.4f deg     sigma = %.4f deg     variance = %.3e deg^2\n', m_acc, s_acc, var_acc);
fprintf('psi_gyro : moyenne = %8.4f deg/s   sigma = %.4f deg/s   variance = %.3e (deg/s)^2\n', m_gyro, s_gyro, var_gyro);
fprintf('biais de derive du gyro (moyenne) = %.4f deg/s\n', m_gyro);
fprintf('datasheet : sigma gyro attendu = %.4f deg/s (0.005*sqrt(%d Hz)) -> mesure/datasheet = %.2f\n', s_gyro_ds, BW_gyro, s_gyro/s_gyro_ds);
fprintf('datasheet : sigma psi_acc attendu = %.4f deg (400 ug/sqrt(Hz), %d Hz)  -> mesure/datasheet = %.2f\n', s_acc_ds, BW_acc, s_acc/s_acc_ds);
fprintf('quantification gyro : 1/131 = %.4f deg/s\n', 1/131);
fprintf('densite de bruit gyro deduite de la mesure : sigma/sqrt(BW) = %.4f deg/s/sqrt(Hz) (datasheet : %.3f)\n', s_gyro/sqrt(BW_gyro), ND_gyro);

% Derive : integration du gyro brut (avec biais) et sans biais
psi_gyro_int    = cumsum(psi_gyro) * Ts;
psi_gyro_int_cb = cumsum(psi_gyro - m_gyro) * Ts;
fprintf('derive apres %.0f s : %.2f deg avec biais, %.2f deg biais retire\n', N*Ts, psi_gyro_int(end), psi_gyro_int_cb(end));

f = nouvelle_fig('4.1 Histogrammes');
subplot(211); histo_gauss(psi_acc);  grid on;
title(sprintf('\\psi_{acc} [deg] : moyenne %.3f, \\sigma = %.3f', m_acc, s_acc));
subplot(212); histo_gauss(psi_gyro); grid on;
title(sprintf('\\psi_{gyro} [deg/s] : moyenne (biais) %.3f, \\sigma = %.3f', m_gyro, s_gyro));
sgtitle(['4.1 Bruit accelero et gyro, robot immobile' suffixe]);
sauve_fig(f, dossier_fig, '1_bruit_acc_gyro', simu);

f = nouvelle_fig('4.1 Signaux bruts');
subplot(311); plot(t, psi_acc);  ylabel('\psi_{acc} [deg]'); grid on;
subplot(312); plot(t, psi_gyro); ylabel('gyro [deg/s]');      grid on;
subplot(313); plot(t, psi_gyro_int, t, psi_gyro_int_cb); grid on;
ylabel('gyro integre [deg]'); xlabel('t [s]'); legend('avec biais', 'biais moyen retire', 'Location', 'best');
sgtitle(['4.1 Signaux bruts et derive du gyro integre' suffixe]);
sauve_fig(f, dossier_fig, '5_signaux_bruts_derive_gyro', simu);

%% Q11 : parametres du Kalman deduits des mesures
R_measure = var_acc;            % variance de la mesure accelero [deg^2]
Q_angle   = var_gyro * Ts;      % Q = Q_angle*Ts = var_gyro*Ts^2 = variance ajoutee a l'angle par pas
fprintf('\n--- Q11 Parametres proposes ---\n');
fprintf('R_measure = %.3e   Q_angle = %.3e   Q_bias = %.3e (choisi)\n', R_measure, Q_angle, Q_bias);
fprintf('Commandes serie pour robot.ino : m%.7f  q%.7f  b%.7f\n', R_measure, Q_angle, Q_bias);

%% Simulation hors ligne
[psi_kf, K0, K1, bias_kf] = kalman_sim(psi_acc, psi_gyro, Ts, Q_angle, Q_bias, R_measure);
psi_cf = zeros(N, 1);
psi_cf(1) = psi_acc(1);
w = psi_gyro - m_gyro;          % le robot retire le biais mesure au demarrage (calibGyroBias)
for k = 2:N
    psi_cf(k) = alpha_cf * (psi_cf(k-1) + w(k)*Ts) + (1 - alpha_cf) * psi_acc(k);
end
% Kalman avec la meme entree que sur le robot (biais du demarrage deja retire)
[psi_kf2, ~, ~, bias_kf2] = kalman_sim(psi_acc, w, Ts, Q_angle, Q_bias, R_measure);

k0 = min(N, round(10/Ts));      % on ignore les 10 premieres secondes (transitoire)
fprintf('\n--- Comparaison (apres %.0f s) ---\n', k0*Ts);
fprintf('sigma psi_acc = %.4f deg | sigma CF = %.4f deg | sigma KF = %.4f deg | sigma KF (biais retire) = %.4f deg\n', ...
        std(psi_acc(k0:end)), std(psi_cf(k0:end)), std(psi_kf(k0:end)), std(psi_kf2(k0:end)));
fprintf('biais estime par le KF en fin d''enregistrement = %.4f deg/s (moyenne gyro = %.4f)\n', bias_kf(end), m_gyro);

f = nouvelle_fig('Q11 Kalman vs complementaire');
for sp = 1:2
    subplot(2, 1, sp);
    if sp == 1, kk = 1:N; else, kk = 1:min(N, round(20/Ts)); end   % 2e trace : 20 premieres secondes
    plot(t(kk), psi_acc(kk), 'Color', [0.75 0.75 0.75]); hold on;
    plot(t(kk), psi_cf(kk),  'Color', [0 0.3 0.9], 'LineWidth', 1);
    plot(t(kk), psi_kf(kk),  'Color', [0.85 0.1 0.1], 'LineWidth', 1);
    plot(t(kk), psi_kf2(kk), '--', 'Color', [0.8 0 0.8], 'LineWidth', 1);
    grid on; xlabel('t [s]'); ylabel('\psi [deg]');
    ylim(m_acc + [-4 4]*s_acc);
end
subplot(211); title('enregistrement complet');
legend('\psi_{acc}', 'complementaire', 'Kalman (gyro brut)', 'Kalman (biais retire)', 'Location', 'northeast');
subplot(212); title('zoom : 20 premieres secondes (transitoire du Kalman)');
sgtitle({['Q11 Kalman vs complementaire, robot immobile' suffixe], ...
         sprintf('apres 10 s : \\sigma_{acc} = %.3f, \\sigma_{CF} = %.3f, \\sigma_{KF} = %.3f deg', ...
                 std(psi_acc(k0:end)), std(psi_cf(k0:end)), std(psi_kf(k0:end)))});
sauve_fig(f, dossier_fig, '2_kalman_vs_cf', simu);

%% Q12 : gain de Kalman vs alpha_cf
K0_inf = K0(end);
fprintf('\n--- Q12 Gain ---\n');
fprintf('K0 en regime permanent = %.4f  -> alpha equivalent = 1 - K0 = %.4f  (alpha_cf = %.3f)\n', K0_inf, 1-K0_inf, alpha_cf);
idx = find(abs(K0 - K0_inf) <= 0.05*K0_inf, 1);
if ~isempty(idx)
    fprintf('K0 a 5 pour cent de sa valeur finale apres %.2f s\n', idx*Ts);
end

f = nouvelle_fig('Q12 Gain de Kalman');
ymax = 1.3 * max([K0; 1-alpha_cf]);
subplot(221);
plot(t, K0, 'r', t, (1-alpha_cf)*ones(N,1), 'b--'); grid on; ylim([0 ymax]);
ylabel('gain'); xlabel('t [s]'); legend('K_0(k) (angle)', '1 - \alpha_{cf}', 'Location', 'best');
title('K_0 et equivalent du complementaire');
subplot(222);
kz = 1:min(N, round(5/Ts));     % zoom sur le transitoire (P part de 0)
plot(t(kz), K0(kz), 'r', t(kz), (1-alpha_cf)*ones(size(kz)), 'b--'); grid on; ylim([0 ymax]);
xlabel('t [s]'); title('zoom : 5 premieres secondes');
subplot(223);
plot(t, K1, 'r'); grid on; xlabel('t [s]'); ylabel('K_1'); title('gain sur le biais');
subplot(224);
plot(t, bias_kf, 'k', t, m_gyro*ones(N,1), 'g--'); grid on; xlabel('t [s]'); ylabel('[deg/s]');
legend('biais estime (KF)', 'moyenne gyro (4.1)', 'Location', 'best'); title('biais gyro');
sgtitle(sprintf('Q12 Gain de Kalman : K_0 permanent = %.4f, 1 - \\alpha_{cf} = %.3f%s', K0_inf, 1-alpha_cf, suffixe));
sauve_fig(f, dossier_fig, '3_gain_K_vs_alpha', simu);

% Influence de R sur le gain permanent (Q_angle et Q_bias fixes)
% (le gain permanent ne depend que de Q, R et Ts, pas des donnees)
rapports = logspace(-3, 3, 25);
K0r = zeros(size(rapports));
for i = 1:length(rapports)
    [~, Kr] = kalman_sim(zeros(3000,1), zeros(3000,1), Ts, Q_angle, Q_bias, R_measure*rapports(i));
    K0r(i) = Kr(end);
end
f = nouvelle_fig('Q12 K0 permanent selon R');
semilogx(R_measure*rapports, K0r, 'o-'); hold on;
semilogx(R_measure, K0_inf, 'r*', 'MarkerSize', 12);
yline_m(1 - alpha_cf);
grid on; xlabel('R_{measure} [deg^2]'); ylabel('K_0 permanent');
legend('K_0 permanent', 'R mesure', '1 - \alpha_{cf}', 'Location', 'best');
title(sprintf('Q12 K_0 permanent selon R (Q_{angle} = %.2e, Q_{bias} = %.1e)%s', Q_angle, Q_bias, suffixe));
sauve_fig(f, dossier_fig, '4_K0_permanent_vs_R', simu);

fprintf('\nFigures enregistrees dans %s\n', dossier_fig);

%% ------------------------------------------------------------------------
function [angle_hist, K0, K1, bias_hist] = kalman_sim(z, u, dt, Q_angle, Q_bias, R)
% Memes equations que Arduino/robot/kalman.cpp (forme matricielle)
F = [1 -dt; 0 1];  B = [dt; 0];  H = [1 0];  Q = diag([Q_angle Q_bias]) * dt;
x = [z(1); 0];     P = zeros(2);
N = length(z);
angle_hist = zeros(N,1); bias_hist = zeros(N,1); K0 = zeros(N,1); K1 = zeros(N,1);
for k = 1:N
    x = F*x + B*u(k);              % Q6 prediction de l'etat
    P = F*P*F' + Q;                % Q7 prediction de la covariance
    S = H*P*H' + R;                % Q8 a) covariance de l'innovation
    K = P*H' / S;                  % Q8 b) gain
    x = x + K*(z(k) - H*x);        % Q9 innovation et mise a jour
    P = (eye(2) - K*H) * P;        % Q10
    angle_hist(k) = x(1); bias_hist(k) = x(2); K0(k) = K(1); K1(k) = K(2);
end
end

function histo_gauss(x)
% Histogramme normalise + densite gaussienne de meme moyenne et ecart-type
[n, c] = hist(x, 50);
bar(c, n / (sum(n) * (c(2)-c(1))), 1); hold on;
xx = linspace(min(x), max(x), 200);
plot(xx, exp(-(xx-mean(x)).^2 / (2*var(x))) / (std(x)*sqrt(2*pi)), 'r', 'LineWidth', 1.5);
end

function yline_m(y)
% ligne horizontale (yline n'existe pas avant R2018b)
xl = xlim; plot(xl, [y y], 'b--');
end

function f = nouvelle_fig(nom)
% Figure a fond clair pour le rapport (theme n'existe qu'a partir de R2025a)
f = figure('Name', nom);
try theme(f, 'light'); catch, end
end

function sauve_fig(f, dossier, nom, simu)
% Enregistre la figure en PNG (suffixe _simule si donnees simulees) puis la ferme
if simu, nom = [nom '_simule']; end
fichier = fullfile(dossier, [nom '.png']);
try
    exportgraphics(f, fichier, 'Resolution', 150);
catch
    set(f, 'PaperPositionMode', 'auto'); saveas(f, fichier);   % versions sans exportgraphics
end
close(f);
fprintf('  -> %s\n', fichier);
end
