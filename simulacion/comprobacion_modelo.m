%% IDENTIFICACIÓN RWIP CON SYSTEM IDENTIFICATION TOOLBOX (solo Prueba 3: +3V y -3V)
% Requiere: System Identification Toolbox y rwip_ss.m en la misma carpeta.
% Etapa 1: tramo libre (motor apagado)   -> It, bb
% Etapa 2: tramo con motor encendido     -> IR, bm, km
% Etapa 3: ajuste conjunto + incertidumbre (+3V y -3V juntos)
clear; clc; close all;

%% 1. DATOS
f_pos = 'Prueba3_20261201_180359.csv';   % 0 -> +3V -> 0
f_neg = 'Prueba3_20261201_180259.csv';   % 0 -> -3V -> 0
D = {leer(f_pos), leer(f_neg)};
nom = {'+3 V', '-3 V'};
Ts = 0.01;

%% 2. PARÁMETROS FIJOS Y SEMILLA
k  = 0.272*9.81*0.12;     % FIJO
Ra = 0.18;                % FIJO
% semilla p0 = [It bb IR bm km]  (usa aquí los valores de tu Etapa 2 si ya los tienes)
p0 = [0.0064036695,å 0.00012, 0.000240825, 3e-06, 0.0069];

% Signo de km según la polaridad real del escalón
cp = 0;
for j = 1:2
    ii = find(D{j}.t >= D{j}.t_on & D{j}.t <= D{j}.t_on + 0.35);
    cp = cp + sum(D{j}.u(ii).*(D{j}.th(ii) - 180));
end
signo_km = -sign(cp);  if signo_km == 0, signo_km = 1; end
fprintf('signo(km) = %+d\n', signo_km);

%% 3. CONJUNTOS DE DATOS (y = theta - 180 en rad)
% Tramo libre (u = 0): desde t_off+0.1 hasta 12 s después
for j = 1:2
    i1 = D{j}.t >= D{j}.t_off + 0.10 & D{j}.t <= min(D{j}.t(end), D{j}.t_off + 12);
    Zlib{j} = iddata(deg2rad(D{j}.th(i1) - 180), D{j}.u(i1), Ts);
    % Registro completo desde 0.2 s antes del escalón (parte del reposo en 180°)
    i2 = D{j}.t >= max(0, D{j}.t_on - 0.20);
    Zful{j} = iddata(deg2rad(D{j}.th(i2) - 180), D{j}.u(i2), Ts);
    % Solo tramo con voltaje
    i3 = D{j}.t >= max(0, D{j}.t_on - 0.20) & D{j}.t <= D{j}.t_off;
    Zstp{j} = iddata(deg2rad(D{j}.th(i3) - 180), D{j}.u(i3), Ts);
end
Z_lib = merge(Zlib{1}, Zlib{2});
Z_stp = merge(Zstp{1}, Zstp{2});
Z_ful = merge(Zful{1}, Zful{2});

%% 4. MODELO GRIS
m = idgrey(@rwip_ss, p0, 'c', {k, Ra, signo_km});
m.Structure.Parameters.Minimum = p0*0.05;
m.Structure.Parameters.Maximum = p0*50;

%% 5. ETAPA 1: péndulo (It, bb) con motor apagado
fprintf('\n==== ETAPA 1: tramo libre (It, bb) ====\n');
m1 = m;  m1.Structure.Parameters.Free = [true true false false false];
opt1 = greyestOptions('InitialState','estimate','Focus','simulation','Display','off');
opt1.SearchOptions.MaxIterations = 100;
m1 = greyest(Z_lib, m1, opt1);
p1 = getpar(m1,'value');  p1 = p1(:)';
fprintf('It = %.6g | bb = %.6g | k/It = %.2f\n', p1(1), p1(2), k/p1(1));

%% 6. ETAPA 2: motor/volante (IR, bm, km) con tramo encendido
fprintf('\n==== ETAPA 2: tramo con motor (IR, bm, km) ====\n');
m2 = idgrey(@rwip_ss, p1, 'c', {k, Ra, signo_km});
m2.Structure.Parameters.Minimum = p0*0.05;
m2.Structure.Parameters.Maximum = p0*50;
m2.Structure.Parameters.Free = [false false true true true];
opt2 = greyestOptions('InitialState','zero','Focus','simulation','Display','off');
opt2.SearchOptions.MaxIterations = 100;
m2 = greyest(Z_stp, m2, opt2);
p2 = getpar(m2,'value');  p2 = p2(:)';
fprintf('IR = %.6g | bm = %.6g | km = %.6g\n', p2(3), p2(4), p2(5));

%% 7. ETAPA 3: ajuste conjunto (+3V y -3V) con todo libre
fprintf('\n==== ETAPA 3: ajuste conjunto ====\n');
m3 = idgrey(@rwip_ss, p2, 'c', {k, Ra, signo_km});
m3.Structure.Parameters.Minimum = p2*0.4;
m3.Structure.Parameters.Maximum = p2*2.5;
opt3 = greyestOptions('InitialState','zero','Focus','simulation','Display','off');
opt3.SearchOptions.MaxIterations = 150;
mid = greyest(Z_ful, m3, opt3);
p = getpar(mid,'value');  p = p(:)';

%% 8. RESULTADOS: MATRICES, INCERTIDUMBRE Y FIT
A = mid.A,  B = mid.B,  C = mid.C,  D_ = mid.D

try
    sig = sqrt(diag(getcov(mid)))';
    nombres = {'It','bb','IR','bm','km'};
    fprintf('\nParámetro   Valor          ±IC95%%\n');
    for i = 1:5
        fprintf('%-6s %14.6g %14.6g\n', nombres{i}, p(i), 1.96*sig(i));
    end
catch
    disp('No se pudo calcular la covarianza.');
end

fprintf('\n---- FIT [%%] ----\n');
y_sim = cell(1,2);  fit_tot = zeros(1,2);
optZ = compareOptions('InitialCondition','zero');
optE = compareOptions('InitialCondition','estimate');
for j = 1:2
    [ys, ft] = compare(Zful{j}, mid, optZ);
    y_sim{j} = ys.OutputData;  fit_tot(j) = ft;
    [~, fs] = compare(Zstp{j}, mid, optZ);
    [~, fl] = compare(Zlib{j}, mid, optE);
    fprintf('%s : Total %.1f | Con motor %.1f | Libre (x0 estimado) %.1f\n', nom{j}, ft, fs, fl);
end

fprintf('\n================ PARÁMETROS FINALES ================\n');
fprintf('k  = %.6g;\n', k);
fprintf('It = %.6g;\n', p(1));
fprintf('IR = %.6g;\n', p(3));
fprintf('bb = %.6g;\n', p(2));
fprintf('bm = %.6g;\n', p(4));
fprintf('ki = %.6g;\n', p(5));
fprintf('ke = ki;\n');
fprintf('Ra = %.6g;\n', Ra);

%% 9. FIGURAS PARA IEEE (PDF vectorial, doble columna = 7.16 in)
set(groot,'defaultAxesFontName','Times New Roman','defaultTextFontName','Times New Roman', ...
          'defaultAxesFontSize',8,'defaultLineLineWidth',1.0);
fig = figure('Color','w','Units','inches','Position',[1 1 7.16 3.6]);
tl = tiledlayout(fig,2,2,'TileSpacing','compact','Padding','compact');
for j = 1:2
    t  = (0:numel(Zful{j}.y)-1)'*Ts;
    th = rad2deg(Zful{j}.y) + 180;
    ym = rad2deg(y_sim{j}) + 180;
    ton = D{j}.t_on - max(0, D{j}.t_on - 0.20);
    toff = D{j}.t_off - max(0, D{j}.t_on - 0.20);
    nexttile(tl,j); hold on; box on; grid on;
    plot(t, th, 'k'); plot(t, ym, '--', 'Color', [0.85 0.1 0.1]);
    xline(ton,':b'); xline(toff,':m');
    ylabel('\theta [°]'); xlim([0 t(end)]);
    title(sprintf('Pulso %s (FIT %.1f%%)', nom{j}, fit_tot(j)), 'FontSize', 8);
    if j == 1, legend({'Experimental','Modelo'},'Box','off','Location','best'); end
    nexttile(tl,j+2); hold on; box on; grid on;
    plot(t, th - ym, 'Color', [0.85 0.1 0.1]); yline(0,'k:');
    xlabel('t [s]'); ylabel('Error [°]'); xlim([0 t(end)]);
end
exportgraphics(fig,'fig_ident_prueba3.pdf','ContentType','vector');

fig2 = figure('Color','w','Units','inches','Position',[1 1 3.5 2.6]);
resid(Z_ful, mid);
exportgraphics(fig2,'fig_ident_residuos.pdf','ContentType','vector');

%% ===================== FUNCIÓN LOCAL =====================
function S = leer(f)
d = rmmissing(readtable(f)); v = d.Properties.VariableNames;
if ismember('Tiempo_s',v), t_raw = d.Tiempo_s; else, t_raw = d.t_s; end
[tt,i] = unique(t_raw - t_raw(1),'stable');
if ismember('Angulo_deg',v),    th = d.Angulo_deg(i);
elseif ismember('pos_deg',v),   th = d.pos_deg(i);
elseif ismember('theta_deg',v), th = d.theta_deg(i);
elseif ismember('pos_rad',v),   th = rad2deg(d.pos_rad(i));
else,                           th = rad2deg(d.theta_rad(i)); end
th = th - 360*round((mean(th)-180)/360);
if ismember('Voltaje_V',v), u = d.Voltaje_V(i); else, u = d.u_V(i); end
S.t  = (0:0.01:tt(end))';
S.th = interp1(tt, th, S.t);
S.u  = interp1(tt, u,  S.t, 'previous', 'extrap');
ia = find(abs(S.u) > 0.1);
S.t_on = S.t(ia(1));  S.t_off = S.t(ia(end));
S.th(S.t < S.t_on) = 180.0;
end