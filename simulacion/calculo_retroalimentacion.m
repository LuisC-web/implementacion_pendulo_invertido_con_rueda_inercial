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
Imax=10;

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

%% 4. Discretizacion (T = 50 ms / 20 Hz)
T = 0.08;

sys_d = c2d(ss(A, B, C, D), T);
G = sys_d.A;
H = sys_d.B;

%% 5. Polos deseados
ts_deseado = 4;                             % s
Mp   = 0.05;                                % 5 % de sobrepaso
zeta = -log(Mp) / sqrt(pi^2 + log(Mp)^2) ;%%  -log(Mp) / sqrt(pi^2 + log(Mp)^2)
wn   = 4 / (zeta * ts_deseado);
s1 = -zeta*wn + 1j*wn*sqrt(1 - zeta^2);
s2 = conj(s1);
s3 = 4 * real(s1);                          % polo real del controlador
polos_s_deseados = [s1, s2, s3];
polos_z_deseados = exp(polos_s_deseados * T);
% Estimador: polos complejos 5x mas rapidos, tercer polo igual al del controlador
polos_s_est = 5*[real(s1), real(s2), real(s3)];


polos_z_est = exp(polos_s_est * T);

%% 6. Ganancia K (forma canonica controlable)
beta  = poly(G);   beta(1)  = [];           % z^3 + b1 z^2 + b2 z + b3 (planta)
alpha = poly(polos_z_deseados);  alpha(1) = [];
K_ = alpha - beta;
M = [H, G*H, G^2*H];                        % matriz de controlabilidad discreta
W = [ 1  beta(1)  beta(2);
      0     1     beta(1);
      0     0        1    ];
S_ctrl = M * W;
Kgain = K_ / S_ctrl;                        % ley u(k) = -Kgain * xhat(k)

%% 7. Estimador actual L_actu
V = [ C*G;
      C*G^2;
      C*G^3 ];
W_act = [ 1        0        0;
          beta(1)  1        0;
          beta(2)  beta(1)  1 ];
alpha_estimador = poly(polos_z_est);
alpha_estimador(1) = [];
S_obs  = W_act * V;
Lbarra = (alpha_estimador - beta)';         % polos del estimador (corregido)
L_actu = S_obs \ Lbarra;
Ae = G - L_actu * C * G;
Be = H - L_actu * C * H;

%% 8. Verificacion
fprintf('\n--- Polos ---\n');
fprintf('A (lazo abierto): %s\n', mat2str(polos_A.', 5));
fprintf('ts_des = %.4f s | zeta = %.6f | wn = %.6f rad/s\n', ts_deseado, zeta, wn);
fprintf('z deseados controlador: %s\n', mat2str(polos_z_deseados, 5));
fprintf('z deseados estimador  : %s\n', mat2str(polos_z_est, 5));
fprintf('eig(G - H*K)      : %s\n', mat2str(eig(G - H*Kgain).', 5));
fprintf('eig(Ae)           : %s\n', mat2str(eig(Ae).', 5));
fprintf('\nbeta  = %s\nalpha = %s\nK_    = %s\n', mat2str(beta,5), mat2str(alpha,5), mat2str(K_,5));
fprintf('Kgain  = [%.8f, %.8f, %.8f]  (|K1| = %.4f)\n', Kgain, abs(Kgain(1)));
fprintf('Lbarra = %s\n', mat2str(Lbarra.',5));
fprintf('L_actu = [%.8f; %.8f; %.8f]\n', L_actu);
if abs(Kgain(1)) >= 12, warning('|K1| >= 12'); end

%% 9. Limites del actuador (informativo)
tau_max = ki*Imax;
fprintf('\nTorque max = %.4f N m | angulo estatico max = %.1f deg | torque a 25 deg = %.4f N m\n', ...
    tau_max, asind(min(1, tau_max/k)), k*sind(25));

%% 10. Exportacion a Arduino
fprintf('\n// --- Copiar y pegar en Arduino ---\n');
fprintf('float K[3] = {%.8g, %.8g, %.8g};\n\n', Kgain(1), Kgain(2), Kgain(3));
fprintf('const float Ae[3][3] = {{%.8g, %.8g, %.8g},\n', Ae(1,1), Ae(1,2), Ae(1,3));
fprintf('                        {%.8g, %.8g, %.8g},\n', Ae(2,1), Ae(2,2), Ae(2,3));
fprintf('                        {%.8g, %.8g, %.8g}};\n', Ae(3,1), Ae(3,2), Ae(3,3));
fprintf('const float Be[3]   = {%.8g, %.8g, %.8g};\n', Be(1), Be(2), Be(3));
fprintf('const float Lest[3] = {%.8g, %.8g, %.8g};\n', L_actu(1), L_actu(2), L_actu(3));