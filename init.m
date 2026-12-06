%% Modelování manipulátoru Stäubli TX40 v Simscape Multibody
clear; clc; close all;

%% Geometrické parametry (DH parametry) [m, rad]
% Posuny ve směru osy z
d1 = 0.320;
d2 = 0.0;
d3 = -0.035;
d4 = 0.225;
d5 = 0.0;
d6 = 0.065;
d = [0.32, 0, -0.035, 0.225, 0, 0.065];

% Délky ramen ve směru osy x
a1 = 0.0;
a2 = 0.225;
a3 = 0.0;
a4 = 0.0;
a5 = 0.0;
a6 = 0.0;
a = [0, 0.225, 0, 0, 0, 0];

% Úhly zkroucení (twist)
alpha1 = pi/2;
alpha2 = 0.0;
alpha3 = pi/2;
alpha4 = -pi/2;
alpha5 = pi/2;
alpha6 = 0.0;
alpha = [pi/2, 0, pi/2, -pi/2, pi/2, 0];

% Úhlové ofsety kloubů
th1_offset = 0.0;
th2_offset = 0;
th3_offset = 0;
th4_offset = 0.0;
th5_offset = 0.0;
th6_offset = 0.0;
theta = [0, 0, 0, 0, 0, 0];

%% Hmotnosti jednotlivých členů [kg]
m0 = 5.8;    % Základna
m1 = 8.8;    % Člen 1
m2 = 6.1;    % Člen 2
m3 = 3.4;    % Člen 3
m4 = 2.8;    % Člen 4
m5 = 0.21;   % Člen 5
m6 = 0.017;  % Člen 6 (příruba)
mefektor = 0.25;
mlaser = 0.0001;
%% Gravitační zrychlení [m/s^2]
g = [0; 0; -9.81];

%% Počáteční natočení kloubů pro simulaci [rad]
q_init = [0; 0; 0; 0; 0; 0];

%% PRIMY KINEMATICKY MODEL DH 
% vypocet transformacni matice z prvniho s.s. na s.s. efektoru
T = eye(4);

for i = 1:6
    T_ie = T * [cos(theta(i)) -sin(theta(i))*cos(alpha(i)) sin(theta(i))*sin(alpha(i)) a(i)*cos(theta(i))
        sin(theta(i)) cos(theta(i))*cos(alpha(i)) -cos(theta(i))*sin(alpha(i)) a(i)*sin(theta(i))
        0 sin(alpha(i)) cos(alpha(i)) d(i)
        0 0 0 1]; % z URM 3 prednasky 
    T = T_ie;
end
T_X = T(1:3, 4); % vektor translace
T_R = T(1:3, 1:3); % matice rotace

x = T_X(1,1);
y = T_X(2,1);
z = T_X(3,1);