%% PARAMETROS RWIP - Modelo en lazo abierto (A, B, C, D)
clear; clc;

%% 1. Datos medidos
g  = 9.81;    % aceleracion de la gravedad [m/s^2]

% Brazo unico (sin contrapeso)
Mb = 0.077;   % masa total del brazo [kg] (45 g)
lb = 0.11;   % distancia del pivote al centro de masa del brazo [m]
Lb = 0.24758; % longitud total del brazo [m]

% Motor y rueda de reaccion
Mm = 0.2412;   % masa del motor [kg]
lm = 0.13;   % distancia del pivote al centro de masa del motor [m]
rm = 0.018;   % radio del motor [m]
MR = 0.057;   % masa de la rueda de reaccion [kg]
lR = 0.130;   % distancia del pivote al centro de masa de la rueda [m]
rR = 0.065;   % radio de la rueda de reaccion [m]

% Parametros electricos, friccion y limite nominal del actuador
ki = 0.0069;  % constante de torque del motor [N*m/A]
ke = 0.0069;  % constante contraelectromotriz [V*s/rad]
Ra = 0.1798;  % resistencia de armadura [Ohm]
bm = 3e-6;    % coeficiente de friccion viscosa del motor [N*m*s/rad]
bb = 1.2e-4;  % coeficiente de friccion viscosa del pivote [N*m*s/rad]
I_arr = 0.343;% corriente de arranque (friccion seca) [A]
Imax  = 10;   % limite nominal de corriente del actuador [A]

%% 2. Inercias, torque gravitacional y friccion seca (sin inercia de encoder ni contrapeso)
Ibo  = (1/12)*Mb*Lb^2 + Mb*lb^2;  % inercia del brazo respecto al pivote [kg*m^2]
Iro  = MR*lR^2;                   % inercia de traslacion de la rueda respecto al pivote [kg*m^2]
Imo  = 0.5*Mm*rm^2 + Mm*lm^2;     % inercia del motor respecto al pivote [kg*m^2]
It   = Ibo + Iro + Imo;           % inercia total del pendulo respecto al pivote [kg*m^2]

IR   = MR*rR^2;                   % inercia propia de la rueda (aro delgado; usar 0.5*MR*rR^2 si es disco solido)
k    = (Mb*lb + Mm*lm + MR*lR)*g; % constante de torque gravitacional neto [N*m]
wn   = sqrt(k/It);                % frecuencia natural no amortiguada [rad/s]
tauc = ki*I_arr;                  % torque de friccion seca / arranque [N*m]

fprintf('Ibo = %.4e | Iro = %.4e | Imo = %.4e\n', Ibo, Iro, Imo);
fprintf('It  = %.4e | IR  = %.4e | k   = %.4f N*m | wn = %.3f rad/s | tau_c = %.4e N*m\n\n', ...
    It, IR, k, wn, tauc);

%% 3. Modelo continuo en espacio de estados: x = [theta; dtheta; wr], u = Va, y = theta
a1 = (bm*Ra + ke*ki)/(It*Ra);
a2 = (bm*Ra + ke*ki)*(It + IR)/(Ra*It*IR);

A = [ 0,     1,      0;
    k/It, -bb/It,  a1;
    -k/It,  bb/It, -a2];

B = [0;
    -ki/(Ra*It);
    ki*(It + IR)/(Ra*It*IR)];

C = [1, 0, 0];
D = 0;

disp('A ='); disp(A);
disp('B ='); disp(B);
disp('C ='); disp(C);
disp('D ='); disp(D);

fprintf('Polos en lazo abierto eig(A): %s\n\n', mat2str(eig(A).', 5));

%% 4. Imprimir bloque listo para copiar al script de control
fprintf('==========================================================================\n');
fprintf('%%%% 1. Parametros fisicos medidos\n');
fprintf('k    = %-14.8g; %% Constante de torque gravitacional [N*m]\n', k);
fprintf('It   = %-14.8g; %% Inercia total respecto al pivote [kg*m^2]\n', It);
fprintf('IR   = %-14.8g; %% Inercia de la rueda de reaccion [kg*m^2]\n', IR);
fprintf('bb   = %-14.8g; %% Friccion viscosa del pivote [N*m*s/rad]\n', bb);
fprintf('bm   = %-14.8g; %% Friccion viscosa del motor [N*m*s/rad]\n', bm);
fprintf('ki   = %-14.8g; %% Constante de torque del motor [N*m/A]\n', ki);
fprintf('ke   = %-14.8g; %% Constante contraelectromotriz [V*s/rad]\n', ke);
fprintf('Ra   = %-14.8g; %% Resistencia de armadura [Ohm]\n', Ra);
fprintf('Imax = %-14.8g; %% Corriente maxima del actuador [A]\n', Imax);
fprintf('==========================================================================\n\n');

%% 5. Tabla separada de limites del actuador (10 A, 12 A, 15 A, 20 A)
I_lista = [10, 12, 15, 20];

fprintf('--- LIMITES DEL ACTUADOR SEGUN CORRIENTE MAXIMA ---\n');
fprintf('%-15s | %-18s | %-20s\n', 'Corriente [A]', 'Torque Max [N*m]', 'Angulo Max [deg]');
fprintf('----------------------------------------------------------\n');
for I_val = I_lista
    tau_lim   = ki * I_val;
    theta_lim = asind(min(1, max(0, (tau_lim - tauc) / k)));
    fprintf('%-15.1f | %-18.4f | %-20.2f\n', I_val, tau_lim, theta_lim);
end
fprintf('----------------------------------------------------------\n');