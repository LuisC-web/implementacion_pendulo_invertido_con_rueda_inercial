%% Verificación de Parámetros y Modelo en Espacio de Estados - RWIP
clear; clc; format shortG;

fprintf('==========================================================\n');
fprintf('1. REGRESIONES LINEALES (CARACTERIZACIÓN DEL MOTOR)\n');
fprintf('==========================================================\n');

% 1.1 Resistencia de armadura (Ra): V vs i (rotor bloqueado)
i_ra = [2.83, 3.94, 4.92];
V_ra = [0.450, 0.622, 0.827];
p_ra = polyfit(i_ra, V_ra, 1); % p_ra(1) = pendiente (Ra), p_ra(2) = intercepto
Ra_calc = p_ra(1);
fprintf('Ra calculada: %.6f Ohm (Intercepto: %.6f V) | Paper: 0.1798 Ohm (Int: -0.0601)\n', ...
    Ra_calc, p_ra(2));

% 1.2 Constante eléctrica (ke) y de torque (ki): e(t) vs w
w_ke = [397.72, 715.45, 1236.53, 1601.48];
e_ke = [2.747, 4.961, 8.381, 11.086];
p_ke = polyfit(w_ke, e_ke, 1);
ke_calc = p_ke(1);
ki_calc = ke_calc; % En unidades SI
fprintf('ke calculada: %.6f V*s/rad (Intercepto: %.6f V) | Paper: 0.0069 (Int: 0.0049)\n', ...
    ke_calc, p_ke(2));

% 1.3 Fricción viscosa (bm) y estática (tau_c) del motor: tau_e vs w
w_bm   = [397.7256, 715.4454, 1236.5309, 1601.4792];
tau_bm = [0.007452, 0.008832, 0.010212, 0.010488];
p_bm = polyfit(w_bm, tau_bm, 1);
bm_calc    = p_bm(1);
tau_c_calc = p_bm(2);
R_corr = corrcoef(w_bm, tau_bm);
R2_bm  = R_corr(1,2)^2;
fprintf('bm calculada: %.4e N*m*s/rad | Paper: 3.00e-06\n', bm_calc);
fprintf('tau_c calc. : %.4e N*m       | Paper: 6.80e-03 (R^2 = %.4f vs Paper: 0.9359)\n\n', ...
    tau_c_calc, R2_bm);

fprintf('==========================================================\n');
fprintf('2. PARÁMETROS MECÁNICOS E INERCIAS (CÁLCULOS IMPLÍCITOS)\n');
fprintf('==========================================================\n');

g = 9.81; % Aceleración de la gravedad [m/s^2]

% Masas medidas [kg]
Mb = 4.40e-2; % Brazo
MR = 4.10e-2; % Rueda de reacción
Mm = 3.41e-1; % Motor

% Distancias al eje de pivote [m]
% Nota: En el texto se menciona longitud total Arm_V10 = 247.58 mm (0.24758 m)
lb_exact = 0.24758; 
lb_table = 0.248;
lR = 0.130;   % Distancia centro de masa rueda al pivote
lm = 0.060;   % Distancia centro de masa motor al pivote

% Inercias respecto al pivote O (aproximación de masa puntual M*l^2)
Ibo = Mb * lb_exact^2;
Iro = MR * lR^2;
Imo = Mm * lm^2;
I_enc = 1.50e-6; % Inercia del rotor del encoder (datasheet)

It_calc = Ibo + Iro + Imo + I_enc;
fprintf('Ibo = %.4e kg*m^2 (Paper Tabla I: 2.70e-03)\n', Ibo);
fprintf('Iro = %.4e kg*m^2 (Paper Tabla I: 6.93e-04)\n', Iro);
fprintf('Imo = %.4e kg*m^2 (Paper Tabla I: 1.23e-03)\n', Imo);
fprintf('It total = %.6e kg*m^2 (Paper Tabla I: 4.62e-03 | Paper Sec IV-D: 4.618e-03)\n', It_calc);

% Inercia propia de la rueda respecto a su centro de masa (IR)
D_wheel = 0.130;       % Diámetro exterior = 130 mm
r_wheel = D_wheel / 2; % Radio = 0.065 m
IR_disco = 0.5 * MR * r_wheel^2; % Ec. (5): (MR * r^2) / 2
IR_aro   = MR * r_wheel^2;       % Sin dividir entre 2 (valor usado en el paper)
fprintf('IR (Ec. 5, disco sólido) = %.4e kg*m^2\n', IR_disco);
fprintf('IR (sin 1/2, aro/paper)  = %.4e kg*m^2 (Paper Sec IV-D: 1.732e-04)\n', IR_aro);

% Constante gravitacional k (Ec. 6)
k_calc = (lb_exact*Mb + lm*Mm + lR*MR) * g;
fprintf('k gravitacional = %.5f N*m/rad (Paper: 0.3599)\n\n', k_calc);

fprintf('==========================================================\n');
fprintf('3. MODELO EN ESPACIO DE ESTADOS (CON VALORES DEL PAPER)\n');
fprintf('==========================================================\n');

% Parámetros exactos usados en la Sección IV-D del documento
k  = 0.3599;
It = 4.618e-3;
IR = 1.732e-4; % <-- OJO: Cambiar a IR_disco (8.661e-5) si se corrige Ec. (5)
Ra = 0.1798;
La = 97.14e-6;
ke = 0.0069;
ki = 0.0069;
bm = 3e-6;
bb = 1.2e-4;

A = [  0,      1,           0,                      0;
      k/It, -bb/It,       bm/It,                 -ki/It;
     -k/It,  bb/It, -bm*(IR+It)/(IR*It),          ki/IR;
       0,      0,        -ke/La,                 -Ra/La ];

B = [0; 0; 0; 1/La];
C = eye(4);
D = zeros(4,1);

disp('Matriz A:'); disp(A);
disp('Matriz B:'); disp(B);

fprintf('==========================================================\n');
fprintf('4. CONTROLABILIDAD Y OBSERVABILIDAD\n');
fprintf('==========================================================\n');

Co = ctrb(A, B);
det_Co  = det(Co);
rank_Co = rank(Co);
fprintf('det(Co)  = %.4e (Paper: -7.4908e+19)\n', det_Co);
fprintf('rank(Co) = %d (Sistema controlable si es 4)\n', rank_Co);

Ob = obsv(A, C);
rank_Ob = rank(Ob);
fprintf('rank(Ob) = %d (Sistema observable si es 4)\n', rank_Ob);