clear all; clc;
%% 1. Parametros fisicos medidos
k  = 0.320198;
It = 0.00537336;
IR = 0.000160803;
bb = 0.00126442;
bm = 0.000142447;
ki = 0.00184178;
ke = ki;
Ra = 0.18;
Imax = 10;

%% 3. Sistema continuo linealizado en theta = 0 (orden 3)
A = [  0,        1,                                          0;
      k/It,    -bb/It,      (bm*Ra + ke*ki) / (It*Ra);
     -k/It,     bb/It,     -(bm*Ra + ke*ki)*(It + IR) / (Ra*It*IR) ];
B = [  0;
      -ki / (Ra*It);
       ki*(It + IR) / (Ra*It*IR) ];
C = [1 0 0];        % solo se mide theta con el encoder LPD3806
D = 0;

Co = ctrb(A, B);  Ob = obsv(A, C);
fprintf('rank(Co)=%d  det(Co)=%.4e | rank(Ob)=%d  det(Ob)=%.4e\n', ...
    rank(Co), det(Co), rank(Ob), det(Ob));
polos_A = eig(A);

%% 4. Discretizacion (T = 80 ms)
T = 0.06;
sys_d = c2d(ss(A, B, C, D), T);
G = sys_d.A;
H = sys_d.B;

%% 5. Polos deseados (3 polos controlador + 1 polo integrador de theta)
ts_deseado =2.5;     
Mp= 0.05;% 
zeta = log(Mp) / sqrt(pi^2 + log(Mp)^2);%-log(Mp) / sqrt(pi^2 + log(Mp)^2)
wn   = 4 / (zeta * ts_deseado);

s1 = -zeta*wn + 1j*wn*sqrt(1 - zeta^2);
s2 = conj(s1);
s3 = 2.5 * real(s1);                        % polo real controlador (suave frente a ruido de encoder)
s4 = 0.6 * real(s1);                        % polo del integrador sobre theta

polos_s_deseados = [s1, s2, s3, s4];
polos_z_deseados = exp(polos_s_deseados * T);

% Estimador: IGUAL al que ya te funciona
polos_s_est = 5 * [real(s1), real(s2), real(s1)];
polos_z_est = exp(polos_s_est * T);

%% 6. Ganancia K y Ki_int sobre C = [1 0 0] (Integrador con fuga)
alpha_leak = 0.96;                          % Evita cancelacion con el cero en z = 1 (25x ganancia DC)
A_aug = [ G,   zeros(3,1);
         -C,   alpha_leak ];
B_aug = [ H;
          0 ];

fprintf('Rango controlabilidad aumentada: %d (cond = %.2e)\n', ...
    rank(ctrb(A_aug, B_aug)), cond(ctrb(A_aug, B_aug)));

K_aug  = place(A_aug, B_aug, polos_z_deseados);
Ki_int = -K_aug(4) / alpha_leak;            % Ganancia integral para v[k] = alpha_leak*v[k-1] + (r - theta)
Kgain  = K_aug(1:3) - Ki_int * C;           % Ganancia de estados [K1, K2, K3]

%% 7. Estimador actual L_actu (SIN CAMBIOS)
beta  = poly(G);   beta(1)  = [];
V = [ C*G;
      C*G^2;
      C*G^3 ];
W_act = [ 1        0        0;
          beta(1)  1        0;
          beta(2)  beta(1)  1 ];
alpha_estimador = poly(polos_z_est);
alpha_estimador(1) = [];
S_obs  = W_act * V;
Lbarra = (alpha_estimador - beta)';
L_actu = S_obs \ Lbarra;
Ae = G - L_actu * C * G;
Be = H - L_actu * C * H;

%% 8. Verificacion exacta del lazo cerrado con integrador en theta
G_total = [ G - H*(Kgain + Ki_int*C),   H*Ki_int*alpha_leak;
           -C,                          alpha_leak          ];

fprintf('\n--- Polos ---\n');
fprintf('A (lazo abierto): %s\n', mat2str(polos_A.', 5));
fprintf('z deseados controlador+int: %s\n', mat2str(polos_z_deseados, 5));
fprintf('eig(G_total)              : %s\n', mat2str(eig(G_total).', 5));
fprintf('eig(Ae)                   : %s\n', mat2str(eig(Ae).', 5));
fprintf('Kgain  = [%.8f, %.8f, %.8f]  (|K1| = %.4f)\n', Kgain, abs(Kgain(1)));
fprintf('Ki_int = %.8f\n', Ki_int);
fprintf('L_actu = [%.8f; %.8f; %.8f]\n', L_actu);
if abs(Kgain(1)) >= 12, warning('|K1| >= 12'); end

%% 9. Limites del actuador (informativo)
tau_max = ki*Imax;
fprintf('\nTorque max = %.4f N m | angulo estatico max = %.1f deg | torque a 25 deg = %.4f N m\n', ...
    tau_max, asind(min(1, tau_max/k)), k*sind(25));

%% 10. Exportacion a Arduino
fprintf('\n// --- Copiar y pegar en Arduino ---\n');
fprintf('const float ALPHA_LEAK = %.4f;\n', alpha_leak);
fprintf('float K[3]       = {%.8g, %.8g, %.8g};\n', Kgain(1), Kgain(2), Kgain(3));
fprintf('float Ki_int     = %.8g;\n\n', Ki_int);
fprintf('const float Ae[3][3]   = {{%.8g, %.8g, %.8g},\n', Ae(1,1), Ae(1,2), Ae(1,3));
fprintf('                          {%.8g, %.8g, %.8g},\n', Ae(2,1), Ae(2,2), Ae(2,3));
fprintf('                          {%.8g, %.8g, %.8g}};\n', Ae(3,1), Ae(3,2), Ae(3,3));
fprintf('const float Be[3]      = {%.8g, %.8g, %.8g};\n', Be(1), Be(2), Be(3));
fprintf('const float Lest[3]    = {%.8g, %.8g, %.8g};\n', L_actu(1), L_actu(2), L_actu(3));