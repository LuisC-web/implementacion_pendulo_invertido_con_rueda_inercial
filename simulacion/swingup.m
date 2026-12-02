%% SIMULACION SWING-UP DESDE 180 GRADOS Y CAPTURA EN VERTICAL (0° / 360°)
% Requiere en Workspace: Kgain, Ae, Be, L_actu, T, k, It, IR, bb, bm, Ra, ke, ki
close all; clc;

req = {'Kgain','Ae','Be','L_actu','T','k','It','IR','bb','bm','Ra','ke','ki'};
for q = 1:numel(req)
    if ~exist(req{q}, 'var')
        error('Falta "%s". Ejecuta primero tu script de diseno.', req{q});
    end
end

%% 1. Parametros optimos (exportados a Arduino) y limites de corriente
U_LIM_CAP = 1.08;             % [V] saturacion en captura (~6.0 A * Ra)
C_SW      = 8.00;             % [rad/s por rad]
V0_SW     = 0.00;             % [rad/s]
U_KICK    = 0.63;             % [V] impulso inicial (~3.5 A * Ra)
THETA_CAP = deg2rad(15.00);   % [rad] ventana angular de captura

inicio     = 'abajo';         % 'abajo' : arranca en reposo exacto en 180 deg
                              % 'caida' : estabiliza 10 deg, cae a t_caida, swing-up
t_sim      = 12.0;            % [s]
t_caida    = 3.0;             % [s] (solo aplica si inicio = 'caida')
N          = round(t_sim / T);
t          = (0:N-1) * T;

Vmax       = 12.0;            % [V] saturacion del puente H
Imax_sw    = 4.0;             % [A] limite reducido para el swing-up
Imax_cap   = U_LIM_CAP / Ra;  % [A] limite para captura (~6.0 A)
di_max_sw  = 3.5;             % [A/muestra] suaviza flancos en swing-up

theta_0    = deg2rad(10);     % angulo inicial si inicio = 'caida'
theta_abj  = deg2rad(180);    % angulo inicial exacto abajo (180 deg = pi rad)
usar_cuant = true;
res_enc    = deg2rad(360/2400);

% --- Parametros del rele de velocidad ---
c_sw       = C_SW;
v0_sw      = V0_SW;
v_max_sw   = 20.0;            % [rad/s]
dv_sw      = 3.0;             % [rad/s]
I_kick     = U_KICK / Ra;     % [A] empujon inicial (~3.5 A)

% --- Ventana de captura y liberacion ---
theta_cap  = THETA_CAP;
dtheta_cap = 3.5;
theta_rel  = deg2rad(40);

%% 2. Coeficientes de la planta no lineal
a1 = (bm*Ra + ke*ki)/(It*Ra);
a2 = (bm*Ra + ke*ki)*(It + IR)/(Ra*It*IR);
b1 = ki/(Ra*It);
b2 = ki*(It + IR)/(Ra*It*IR);

f_nl = @(st, u_in) [ ...
    st(2); ...
    (k/It)*sin(st(1)) - (bb/It)*st(2) + a1*st(3) - b1*u_in; ...
   -(k/It)*sin(st(1)) + (bb/It)*st(2) - a2*st(3) + b2*u_in ];

%% 3. Condiciones iniciales y maquina de estados
switch inicio
    case 'abajo'
        x = [theta_abj; 0; 0];  estado = 3;
    otherwise
        x = [theta_0; 0; 0];    estado = 1;
end
x_hat      = [x(1); 0; 0];
phi_est    = 0;
delta_prev = atan2(sin(x(1)), cos(x(1)));
u_prev     = 0;
i_sw_prev  = 0;
estado_ant = estado;

hist_theta  = zeros(1, N);
hist_u      = zeros(1, N);
hist_dphi   = zeros(1, N);
hist_phiest = zeros(1, N);
hist_i      = zeros(1, N);
hist_estado = zeros(1, N);

%% 4. Bucle de simulacion discreta
for idx = 1:N
    % Lectura del encoder envuelta en (-pi, pi] para el controlador
    delta = atan2(sin(x(1)), cos(x(1)));
    if usar_cuant, delta = round(delta/res_enc)*res_enc; end

    if idx == 1
        theta_dot = 0;
    else
        theta_dot = atan2(sin(delta - delta_prev), cos(delta - delta_prev)) / T;
    end

    if estado == 2 || estado == 3
        phi_est = phi_est + T*( -(k/It)*sin(delta) + (bb/It)*theta_dot ...
                                - a2*phi_est + b2*u_prev );
    end

    % --- Transiciones ---
    if estado == 1 && t(idx) >= t_caida
        estado = 2;
        x(2) = x(2) + 0.12;
    elseif estado == 2
        if abs(delta) >= deg2rad(170) || (abs(delta) > pi/2 && delta*delta_prev < 0)
            estado = 3;
            i_sw_prev = 0;
        end
    elseif estado == 3
        if abs(delta) <= theta_cap && abs(theta_dot) <= dtheta_cap && delta*theta_dot <= 0
            estado = 4;
        end
    elseif estado == 4 && abs(delta) > theta_rel
        estado = 3;
        i_sw_prev = 0;
    end

    % --- Accion de control ---
    switch estado
        case 1  % Estabilizacion inicial
            if idx == 1
                x_hat = [delta; 0; 0];
            else
                x_hat = Ae*x_hat + Be*u_prev + L_actu*delta;
            end
            u = -Kgain * x_hat;
            phi_est = x_hat(3);
            I_lim_act = Imax_cap;

        case 2  % Caida libre
            u = 0;
            I_lim_act = Imax_sw;

        case 3  % Swing-up
            if abs(theta_dot) < 0.3 && abs(delta) > deg2rad(150)
                if delta >= 0, i_ref = I_kick; else, i_ref = -I_kick; end
            else
                vref  = min(v0_sw + c_sw*abs(delta), v_max_sw);
                sat   = max(min((vref - abs(theta_dot))/dv_sw, 1), -1);
                i_ref = -Imax_sw * sign(theta_dot) * sat;
            end
            i_ref     = max(min(i_ref, i_sw_prev + di_max_sw), i_sw_prev - di_max_sw);
            i_ref     = max(min(i_ref, Imax_sw), -Imax_sw);
            i_sw_prev = i_ref;

            u = Ra * i_ref + ke * phi_est;
            I_lim_act = Imax_sw;

        case 4  % Captura y estabilizacion
            if estado_ant ~= 4
                x_hat = [delta; theta_dot; phi_est];
            else
                x_hat = Ae*x_hat + Be*u_prev + L_actu*delta;
            end
            u = -Kgain * x_hat;
            phi_est = x_hat(3);
            I_lim_act = Imax_cap;
    end

    % Saturacion final
    u = max(min(u, Vmax), -Vmax);
    u = max(min(u, ke*phi_est + I_lim_act*Ra), ke*phi_est - I_lim_act*Ra);
    i_mot = (u - ke*x(3)) / Ra;

    % Guardamos el angulo continuo (sin atan2) para evitar el salto 180 <-> -180
    hist_theta(idx)  = rad2deg(x(1));
    hist_u(idx)      = u;
    hist_dphi(idx)   = x(3);
    hist_phiest(idx) = phi_est;
    hist_i(idx)      = i_mot;
    hist_estado(idx) = estado;

    delta_prev = delta;
    u_prev     = u;
    estado_ant = estado;

    dt = T / 20;
    for sub = 1:20
        k1 = f_nl(x, u);
        k2 = f_nl(x + 0.5*dt*k1, u);
        k3 = f_nl(x + 0.5*dt*k2, u);
        k4 = f_nl(x + dt*k3, u);
        x  = x + (dt/6)*(k1 + 2*k2 + 2*k3 + k4);
    end
end

%% 5. Resumen y graficas
t_180 = t(find(hist_estado == 3, 1, 'first'));
t_rec = t(find(hist_estado == 4, 1, 'first'));
i_pico_sw  = max(abs(hist_i(hist_estado == 3)));
i_pico_cap = max(abs(hist_i(hist_estado == 4)));

fprintf('Inicio: %s (%.0f deg) | Corriente max Swing-Up: %.2f A | En Captura: %.2f A\n', ...
        inicio, hist_theta(1), i_pico_sw, i_pico_cap);
if ~isempty(t_rec)
    fprintf('Capturado en t = %.2f s (angulo final: %.2f deg).\n', t_rec, hist_theta(end));
end

figure('Color', 'w');
subplot(4,1,1);
plot(t, hist_theta, 'b', 'LineWidth', 1.5); hold on;
yline(0, '--r', 'Vertical (0°)');
yline(360, '--r', 'Vertical (360°)');
yline(180, ':k', 'Abajo (180°)');
if strcmp(inicio, 'caida'), xline(t_caida, '--m', 'Caida'); end
if ~isempty(t_180), xline(t_180, '--g', 'Swing-Up'); end
if ~isempty(t_rec), xline(t_rec, '--c', 'Captura'); end
ylabel('\theta continuo (°)'); ylim([-20 380]); grid on;
title(sprintf('Arranque en 180° (continuo): C_{sw}=%.1f | V0_{sw}=%.1f | U_{kick}=%.2fV | U_{cap}=%.2fV', ...
      C_SW, V0_SW, U_KICK, U_LIM_CAP));

subplot(4,1,2);
plot(t, hist_u, 'k', 'LineWidth', 1.5); ylabel('u (V)'); grid on;

subplot(4,1,3);
plot(t, hist_i, 'Color', [0.85 0.33 0.1], 'LineWidth', 1.5); hold on;
yline(Imax_sw, '--b', 'Lim Swing-Up'); yline(-Imax_sw, '--b');
yline(Imax_cap, ':r', 'Lim Captura'); yline(-Imax_cap, ':r');
ylabel('i motor (A)'); grid on;

subplot(4,1,4);
plot(t, hist_dphi, 'g', 'LineWidth', 1.5); hold on;
plot(t, hist_phiest, 'm--', 'LineWidth', 1.2);
legend('real', 'estimada', 'Location', 'best');
ylabel('\omega_{rueda} (rad/s)'); xlabel('Tiempo (s)'); grid on;