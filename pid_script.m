%**************************************************************************
% Inverted Pendulum: Simulink Modeling
% State Vector :    X = [ x x_dot psi psi_dot ]
% Output :          Y = [ x theta ]
%**************************************************************************
clear;
clc;
close all;
%**************************************************************************
% Parameters
m_w = 11e-3;            % Weight wheel [kg]
m_mot = 18e-3+10e-3;    % Weight motor+support [kg]
m_b = 0.297;            % CONRAD NIMH SUB-C 2000 MAH x 6 battery weight
%m_nimh = 0.17;         % RS PRO 7.2V NiMH 2Ah AA x 6 battery weight
m_i = 0.358;            % Weight of driver card+motors+wheels+battery+wires
m_p = 0.049;            % Arduino Mega Card + 4xSpacer
%M = m_i + m_p;          % Total weight of the cart [kg]b = 0.1;                % Coefficient of friction for cart [N/m/sec]
b = 6.85e-4;            % Coefficient of friction for cart [N/m/sec]
Ip = 1.375e-04;         % Mass moment of inertia of the pendulum [kg.m²]
g = 9.81;
l = 2.1e-2;             % Length to pendulum center of mass [m]

%**************************************************************************
% DC Motor section
r_w = 27e-3;            % Radius of the wheels [m]
R = 12.5;               % Nominal terminal resistance [Ohms]
I_nom = 170e-3;         % Current Rating [A]
T_nom = 0.0196;         % Rated Torque [Nm] (1 kg-cm is equal to 0.0980665 newton meter)
kphi = 0.105;           % DC motor back EMF constant [V.sec/rad]
n = 1/30;               % Gear ratio
% ***** DC motor torque constant [Nm/A] *****
%kt = T_nom/I_nom;
K_u = 2*kphi/(r_w*R);   % Gain tension -> force [N/V] (2 moteurs dans le modèle Simulink)

%**************************************************************************
% Transfer Fonction Form
% psi(s)/F(s) = (m_p*l/q)*s / (s^3 + b*(Ip+m_p*l^2)/q*s^2 - (m_i+m_p)*m_p*g*l/q*s - b*m_p*g*l/q)
% x(s)/F(s)   = ((Ip+m_p*l^2)/q*s^2 - m_p*g*l/q) / (s*(même dénominateur))
q = (m_i+m_p)*(Ip+m_p*l^2)-m_p^2*l^2;
num_FT_psi = [m_p*l/q 0];
den_FT_psi = [1 b*(Ip+m_p*l^2)/q -(m_i+m_p)*m_p*g*l/q -b*m_p*g*l/q];
num_FT_x = [(Ip+m_p*l^2)/q 0 -m_p*g*l/q];
den_FT_x = [1 b*(Ip+m_p*l^2)/q -(m_i+m_p)*m_p*g*l/q -b*m_p*g*l/q 0];

%**************************************************************************
%PID controller (erreur en rad, commande en V)
% Réglage : 1) Kp=Ki=Kd=0 -> chute ; 2) Kp seul (> 6.4 V/rad) -> oscillations ;
%           3) + Kd -> amortissement ; 4) + Ki -> arrêt de la dérive en x
Kp = 15;     % [V/rad]
Ki = 0.1;    % [V/rad] par période : yi(n) = yi(n-1) + Ki*e(n)  (Ki/Ts = 10 V/(rad.s))
Kd = 1;      % [V.s/rad]

%**************************************************************************
stopSimu = 5;
Ts = 5e-3;             % Identique à la période d'échantillonnage de la carte (partie 3)
% ***** feedback loop test *****
V_mot = 1;
theta_ref = 0;
sim('pid_simu');
figure;
subplot(311);
plot(t,x,'linewidth',2); grid on;
xlabel('t   [sec]'), ylabel('x   [m]');
subplot(312);
plot(t,psi*180/pi,'linewidth',2); grid on;
xlabel('t   [sec]'), ylabel('\psi   [deg]');
subplot(313);
plot(t,U_DC/K_u,'linewidth',2); grid on;   % U_DC est enregistré après le gain K_u (force) -> /K_u pour la tension
xlabel('t   [sec]'), ylabel('U_{DC}   [V]');

