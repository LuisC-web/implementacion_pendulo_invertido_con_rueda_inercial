function rwip_gui
% RWIP_GUI  Interfaz UX/UI en tiempo real para control y telemetria del RWIP
% Compatible con telemetria de 8 columnas: [k, est, y, u, x1, x2, x3, v]
% y 7 columnas: [k, est, y, u, x1, x2, x3].

% ---------------- Estado interno y configuracion ----------------
T           = 0.06;                 % Se actualiza automaticamente al leer "T,..."
r2d         = 180 / pi;
wrap        = @(a) atan2(sin(a), cos(a));
D           = zeros(0, 8);          % [k, est, y, u, x1, x2, x3, v] en rad y rad/s
s           = [];                   % Objeto serialport
tmr         = [];                   % Timer de lectura en tiempo real
estActual   = -1;
pausado     = false;
vista15s    = true;
autoEscalaY = true;
uLimCap     = 8.0;                  % Referencia visual de saturacion [V]
kiActual    = 0.43452887;           % Ganancia integral por defecto del firmware

% Paleta de colores
C.bg       = [0.94 0.95 0.97];
C.card     = [1.00 1.00 1.00];
C.border   = [0.82 0.85 0.90];
C.text     = [0.10 0.13 0.18];
C.muted    = [0.42 0.47 0.55];
C.primary  = [0.86 0.93 1.00];
C.success  = [0.84 0.96 0.88];
C.warning  = [1.00 0.93 0.78];
C.danger   = [0.99 0.86 0.86];
C.dangerTx = [0.68 0.06 0.06];

% ---------------- Ventana Principal ----------------
f = figure('Name','RWIP Studio - Control y Telemetria en Tiempo Real', ...
           'NumberTitle','off', ...
           'Position',[60 35 1260 800], ...
           'Color',C.bg, ...
           'CloseRequestFcn',@cerrar, ...
           'KeyPressFcn',@teclaRapida);

% =========================================================================
% COLUMNA IZQUIERDA: RAIL DE CONTROL Y SEGURIDAD
% =========================================================================
rail = uipanel(f,'Units','normalized','Position',[0.012 0.015 0.285 0.97], ...
               'BackgroundColor',C.bg,'BorderType','none');

% --- Tarjeta 1: Conexion Hardware ---
pCon = crearTarjeta(rail, [0 0.835 1 0.165], 'CONEXION HARDWARE');

pp = uicontrol(pCon,'Style','popupmenu','String',listaPuertos(), ...
               'Units','normalized','Position',[0.04 0.56 0.45 0.28], ...
               'FontSize',9.5,'BackgroundColor',C.card,'ForegroundColor',C.text);

uicontrol(pCon,'Style','pushbutton','String','Refrescar', ...
          'Units','normalized','Position',[0.51 0.56 0.21 0.28], ...
          'FontSize',9,'ForegroundColor',C.text, ...
          'TooltipString','Buscar puertos serie disponibles', ...
          'Callback',@(~,~) set(pp,'String',listaPuertos(),'Value',1));

bc = uicontrol(pCon,'Style','pushbutton','String','Conectar', ...
               'Units','normalized','Position',[0.74 0.56 0.22 0.28], ...
               'FontSize',9.5,'FontWeight','bold', ...
               'BackgroundColor',C.primary,'ForegroundColor',C.text, ...
               'Callback',@conectar);

lblConn = uicontrol(pCon,'Style','text','String','Desconectado  |  115200 baud', ...
                    'Units','normalized','Position',[0.04 0.14 0.92 0.26], ...
                    'HorizontalAlignment','left','FontSize',8.8, ...
                    'BackgroundColor',C.card,'ForegroundColor',C.muted);

% --- Tarjeta 2: Estado del Sistema y Parada de Seguridad ---
pSaf = crearTarjeta(rail, [0 0.585 1 0.235], 'ESTADO Y SEGURIDAD');

lblEstado = uicontrol(pSaf,'Style','text','String','DESCONECTADO', ...
                      'Units','normalized','Position',[0.04 0.62 0.92 0.24], ...
                      'FontSize',10,'FontWeight','bold', ...
                      'BackgroundColor',[0.88 0.90 0.93],'ForegroundColor',C.text);

btnStop = uicontrol(pSaf,'Style','pushbutton','String','PARAR MOTOR  (S / Esc)', ...
                    'Units','normalized','Position',[0.04 0.10 0.92 0.44], ...
                    'FontSize',11,'FontWeight','bold','Enable','off', ...
                    'BackgroundColor',C.danger,'ForegroundColor',C.dangerTx, ...
                    'TooltipString','Corta el voltaje del puente H inmediatamente (u = 0 V)', ...
                    'Callback',@(~,~) enviar("S"));

% --- Panel con Pestanas (Controles) ---
tg = uitabgroup(rail,'Units','normalized','Position',[0 0 1 0.57]);
tabOp  = uitab(tg,'Title',' Operacion ','BackgroundColor',C.card);
tabTun = uitab(tg,'Title',' Sintonizacion ','BackgroundColor',C.card);
tabId  = uitab(tg,'Title',' Pruebas / ID ','BackgroundColor',C.card);

% ==================== PESTANA 1: OPERACION ====================
uicontrol(tabOp,'Style','text','String','1. Calibracion de referencia (requiere PARADO)', ...
          'Units','normalized','Position',[0.05 0.89 0.90 0.06], ...
          'HorizontalAlignment','left','FontWeight','bold','FontSize',9, ...
          'BackgroundColor',C.card,'ForegroundColor',C.text);

btnCalB = uicontrol(tabOp,'Style','pushbutton','String','Cal. Abajo (+180°)', ...
                    'Units','normalized','Position',[0.05 0.78 0.44 0.09], ...
                    'FontSize',9,'ForegroundColor',C.text,'Enable','off', ...
                    'TooltipString','Pendulo quieto colgando abajo (comando B)', ...
                    'Callback',@(~,~) enviar("B"));

btnCalA = uicontrol(tabOp,'Style','pushbutton','String','Cal. Arriba (0°)', ...
                    'Units','normalized','Position',[0.51 0.78 0.44 0.09], ...
                    'FontSize',9,'ForegroundColor',C.text,'Enable','off', ...
                    'TooltipString','Pendulo sostenido vertical arriba (comando A)', ...
                    'Callback',@(~,~) enviar("A"));

btnInv = uicontrol(tabOp,'Style','pushbutton','String','Invertir Sentido Encoder (I)', ...
                   'Units','normalized','Position',[0.05 0.67 0.90 0.085], ...
                   'FontSize',9,'ForegroundColor',C.text,'Enable','off', ...
                   'TooltipString','Invierte el signo del encoder por software (comando I)', ...
                   'Callback',@(~,~) enviar("I"));

uicontrol(tabOp,'Style','text','String','2. Modos de control del pendulo', ...
          'Units','normalized','Position',[0.05 0.56 0.90 0.06], ...
          'HorizontalAlignment','left','FontWeight','bold','FontSize',9, ...
          'BackgroundColor',C.card,'ForegroundColor',C.text);

btnGS = uicontrol(tabOp,'Style','pushbutton','String','Swing-Up (GS)', ...
                  'Units','normalized','Position',[0.05 0.43 0.53 0.11], ...
                  'FontSize',9.5,'FontWeight','bold','Enable','off', ...
                  'BackgroundColor',C.primary,'ForegroundColor',C.text, ...
                  'TooltipString','Eleva el pendulo y apaga el motor al llegar arriba', ...
                  'Callback',@(~,~) arrancar("GS"));

btnStopSW = uicontrol(tabOp,'Style','pushbutton','String','Parar Swing-Up', ...
                      'Units','normalized','Position',[0.60 0.43 0.35 0.11], ...
                      'FontSize',9,'FontWeight','bold','Enable','off', ...
                      'BackgroundColor',C.warning,'ForegroundColor',C.text, ...
                      'TooltipString','Detiene el swing-up inmediatamente (S)', ...
                      'Callback',@(~,~) enviar("S"));

btnGC = uicontrol(tabOp,'Style','pushbutton','String','Solo Control  (|theta| < 30°)', ...
                  'Units','normalized','Position',[0.05 0.29 0.90 0.11], ...
                  'FontSize',9.5,'FontWeight','bold','Enable','off', ...
                  'BackgroundColor',C.success,'ForegroundColor',C.text, ...
                  'TooltipString','Activa estabilizacion lineal (sostener cerca de 0 deg)', ...
                  'Callback',@(~,~) arrancar("GC"));

btnG = uicontrol(tabOp,'Style','pushbutton','String','Automatico: Swing-Up + Control (G)', ...
                 'Units','normalized','Position',[0.05 0.15 0.90 0.11], ...
                 'FontSize',9.5,'FontWeight','bold','Enable','off', ...
                 'BackgroundColor',[0.76 0.93 0.84],'ForegroundColor',C.text, ...
                 'TooltipString','Ciclo completo autonomo con recaptura ante caidas', ...
                 'Callback',@(~,~) arrancar("G"));

uicontrol(tabOp,'Style','text', ...
          'String','Mueve el pendulo con la mano para verificar que theta cambia en tiempo real.', ...
          'Units','normalized','Position',[0.05 0.02 0.90 0.10], ...
          'HorizontalAlignment','left','FontSize',8.2, ...
          'BackgroundColor',C.card,'ForegroundColor',C.muted);

% ==================== PESTANA 2: SINTONIZACION ====================
uicontrol(tabTun,'Style','text','String','Ajuste en vivo de ganancias, integrador y limites', ...
          'Units','normalized','Position',[0.05 0.89 0.90 0.06], ...
          'HorizontalAlignment','left','FontWeight','bold','FontSize',9, ...
          'BackgroundColor',C.card,'ForegroundColor',C.text);

paramSpecs = {
    'K1 (Angulo):',       '-46.1400', 'K1=', 0.79;
    'K2 (Vel. Pendulo):', '-5.5029',  'K2=', 0.68;
    'K3 (Vel. Rueda):',   '-0.02975', 'K3=', 0.57;
    'KI (Integrador):',   '0.4345',   'KI=', 0.46;
    'UC (Sat. Ctrl [V]):','8.0',      'UC=', 0.35;
    'DZ (Zona Muerta):',  '0.0',      'DZ=', 0.24
};

nParams  = size(paramSpecs, 1);
edParam  = gobjects(nParams, 1);
btnParam = gobjects(nParams, 1);

for idx = 1:nParams
    yPos = paramSpecs{idx,4};
    uicontrol(tabTun,'Style','text','String',paramSpecs{idx,1}, ...
              'Units','normalized','Position',[0.05 yPos 0.44 0.075], ...
              'HorizontalAlignment','left','FontSize',8.8, ...
              'BackgroundColor',C.card,'ForegroundColor',C.text);

    edParam(idx) = uicontrol(tabTun,'Style','edit','String',paramSpecs{idx,2}, ...
                             'Units','normalized','Position',[0.50 yPos+0.008 0.23 0.078], ...
                             'FontSize',8.8,'BackgroundColor',C.card,'ForegroundColor',C.text);

    btnParam(idx) = uicontrol(tabTun,'Style','pushbutton','String','Set', ...
                              'Units','normalized','Position',[0.75 yPos+0.008 0.20 0.078], ...
                              'FontSize',8.6,'ForegroundColor',C.text,'Enable','off', ...
                              'Callback',crearCallbackParam(paramSpecs{idx,3}, edParam(idx)));
end

btnSetAll = uicontrol(tabTun,'Style','pushbutton','String','Aplicar Todos los Parametros', ...
                      'Units','normalized','Position',[0.05 0.11 0.90 0.095], ...
                      'FontSize',9,'FontWeight','bold','Enable','off', ...
                      'BackgroundColor',C.primary,'ForegroundColor',C.text, ...
                      'Callback',@enviarTodosParametros);

uicontrol(tabTun,'Style','text','String','Nota: Los cambios aplican en RAM hasta reiniciar el Arduino.', ...
          'Units','normalized','Position',[0.05 0.02 0.90 0.07], ...
          'HorizontalAlignment','left','FontSize',8, ...
          'BackgroundColor',C.card,'ForegroundColor',C.muted);

% ==================== PESTANA 3: PRUEBAS / ID ====================
uicontrol(tabId,'Style','text','String','Lazo abierto: Voltaje directo al motor (M<V>)', ...
          'Units','normalized','Position',[0.05 0.88 0.90 0.06], ...
          'HorizontalAlignment','left','FontWeight','bold','FontSize',9, ...
          'BackgroundColor',C.card,'ForegroundColor',C.text);

ev = uicontrol(tabId,'Style','edit','String','0.8', ...
               'Units','normalized','Position',[0.05 0.77 0.30 0.09], ...
               'FontSize',9.5,'BackgroundColor',C.card,'ForegroundColor',C.text);

btnMan = uicontrol(tabId,'Style','pushbutton','String','Aplicar Voltaje [V]', ...
                   'Units','normalized','Position',[0.38 0.77 0.57 0.09], ...
                   'FontSize',9,'FontWeight','bold','Enable','off', ...
                   'BackgroundColor',C.warning,'ForegroundColor',C.text, ...
                   'Callback',@(~,~) enviar("M"+strtrim(string(get(ev,'String')))));

presetsV = [-2.0, -0.8, 0.0, 0.8, 2.0];
btnPre   = gobjects(numel(presetsV),1);
for k = 1:numel(presetsV)
    vPre = presetsV(k);
    xPre = 0.05 + (k-1)*0.182;
    btnPre(k) = uicontrol(tabId,'Style','pushbutton','String',sprintf('%+.1fV',vPre), ...
                          'Units','normalized','Position',[xPre 0.66 0.17 0.08], ...
                          'FontSize',8.2,'ForegroundColor',C.text,'Enable','off', ...
                          'Callback',crearCallbackPreset(vPre));
end

uicontrol(tabId,'Style','text','String','Identificacion por caida libre (F<grados>)', ...
          'Units','normalized','Position',[0.05 0.51 0.90 0.06], ...
          'HorizontalAlignment','left','FontWeight','bold','FontSize',9, ...
          'BackgroundColor',C.card,'ForegroundColor',C.text);

uicontrol(tabId,'Style','text','String','Angulo inicial [deg]:', ...
          'Units','normalized','Position',[0.05 0.40 0.42 0.07], ...
          'HorizontalAlignment','left','FontSize',9, ...
          'BackgroundColor',C.card,'ForegroundColor',C.text);

ef = uicontrol(tabId,'Style','edit','String','200', ...
               'Units','normalized','Position',[0.48 0.40 0.22 0.085], ...
               'FontSize',9.5,'BackgroundColor',C.card,'ForegroundColor',C.text);

btnFijar = uicontrol(tabId,'Style','pushbutton','String','Fijar y Grabar 120 s', ...
                     'Units','normalized','Position',[0.05 0.28 0.90 0.095], ...
                     'FontSize',9,'FontWeight','bold','Enable','off', ...
                     'BackgroundColor',C.primary,'ForegroundColor',C.text, ...
                     'Callback',@(~,~) arrancar("F"+strtrim(string(get(ef,'String')))));

uicontrol(tabId,'Style','text', ...
          'String','1. Pulsa Fijar  2. Lleva el pendulo al angulo y sostenlo 0.6 s  3. Sueltalo para grabar con u=0.', ...
          'Units','normalized','Position',[0.05 0.08 0.90 0.17], ...
          'HorizontalAlignment','left','FontSize',8.2, ...
          'BackgroundColor',C.card,'ForegroundColor',C.muted);

% =========================================================================
% COLUMNA DERECHA: TELEMETRIA, KPIs Y GRAFICAS EN PESTANAS
% =========================================================================
mainArea = uipanel(f,'Units','normalized','Position',[0.305 0.015 0.683 0.97], ...
                   'BackgroundColor',C.bg,'BorderType','none');

kpiTitles = {'ANGULO (theta) / ERROR (e)', 'VEL. PENDULO (x2 est)', 'VEL. RUEDA (x3 est)', 'CONTROL u[k] / INT. v[k]'};
kpiInit   = {'--- deg', '--- deg/s', '--- deg/s', '0.00 V'};
kpiVal    = gobjects(4,1);
kpiCard   = gobjects(4,1);

for i = 1:4
    xKpi = (i-1)*0.252;
    kpiCard(i) = crearTarjeta(mainArea, [xKpi 0.885 0.244 0.115], kpiTitles{i});
    kpiVal(i)  = uicontrol(kpiCard(i),'Style','text','String',kpiInit{i}, ...
                           'Units','normalized','Position',[0.05 0.12 0.90 0.56], ...
                           'FontSize',12.5,'FontWeight','bold', ...
                           'BackgroundColor',C.card,'ForegroundColor',C.text);
end

pTools = uipanel(mainArea,'Units','normalized','Position',[0 0.822 1 0.052], ...
                 'BackgroundColor',C.card,'BorderType','line','HighlightColor',C.border);

btnWin = uicontrol(pTools,'Style','pushbutton','String','Vista: Ultimos 15 s', ...
                   'Units','normalized','Position',[0.012 0.14 0.165 0.72], ...
                   'FontSize',8.5,'FontWeight','bold', ...
                   'BackgroundColor',C.primary,'ForegroundColor',C.text, ...
                   'Callback',@alternarVentana);

btnAutoY = uicontrol(pTools,'Style','pushbutton','String','Auto-escala Y: ON', ...
                     'Units','normalized','Position',[0.185 0.14 0.165 0.72], ...
                     'FontSize',8.5,'FontWeight','bold', ...
                     'BackgroundColor',C.primary,'ForegroundColor',C.text, ...
                     'TooltipString','Ajusta automaticamente la escala vertical a los datos visibles', ...
                     'Callback',@alternarAutoEscala);

btnPausa = uicontrol(pTools,'Style','pushbutton','String','Pausar Grafica', ...
                     'Units','normalized','Position',[0.358 0.14 0.14 0.72], ...
                     'FontSize',8.5,'ForegroundColor',C.text, ...
                     'Callback',@alternarPausa);

uicontrol(pTools,'Style','pushbutton','String','Limpiar', ...
          'Units','normalized','Position',[0.506 0.14 0.10 0.72], ...
          'FontSize',8.5,'ForegroundColor',C.text, ...
          'Callback',@limpiar);

lblMuestras = uicontrol(pTools,'Style','text','String','Muestras: 0 | T = 0.060 s', ...
                        'Units','normalized','Position',[0.615 0.20 0.21 0.58], ...
                        'FontSize',8.3,'HorizontalAlignment','center', ...
                        'BackgroundColor',C.card,'ForegroundColor',C.muted);

uicontrol(pTools,'Style','pushbutton','String','Exportar .mat', ...
          'Units','normalized','Position',[0.835 0.14 0.153 0.72], ...
          'FontSize',8.5,'FontWeight','bold', ...
          'BackgroundColor',C.success,'ForegroundColor',C.text, ...
          'Callback',@guardar);

% --- Grupo de Pestanas de Graficas ---
tgPlots = uitabgroup(mainArea,'Units','normalized','Position',[0 0.065 1 0.745], ...
                     'SelectionChangedFcn',@alCambiarTabGraficas);
tabEstados = uitab(tgPlots,'Title',' Estados y Planta (4x1) ','BackgroundColor',C.card);
tabError   = uitab(tgPlots,'Title',' Error e[k] y Control u[k] ','BackgroundColor',C.card);

% ==================== GRAFICAS TAB 1: ESTADOS Y PLANTA ====================
axPos = {[0.08 0.770 0.89 0.175], ...
         [0.08 0.530 0.89 0.175], ...
         [0.08 0.290 0.89 0.175], ...
         [0.08 0.060 0.89 0.175]};
axTit = {'Posicion Angular \theta [^\circ]', ...
         'Velocidad Angular \theta'' [^\circ/s]', ...
         'Velocidad de Rueda \omega_R [^\circ/s]', ...
         'Senal de Control u[k] [V]'};

ax = gobjects(4,1);
for i = 1:4
    ax(i) = axes('Parent',tabEstados,'Position',axPos{i},'Color',[0.99 0.99 1.0], ...
                 'Box','on','FontSize',8.5,'XColor',C.text,'YColor',C.text);
    hold(ax(i),'on'); grid(ax(i),'on');
    ax(i).GridAlpha = 0.18;
    xlim(ax(i), [0 15]);
    title(ax(i),axTit{i},'FontSize',9.2,'FontWeight','bold','Color',C.text);
end
xlabel(ax(4),'Tiempo [s]','FontSize',8.8,'Color',C.muted);

yline(ax(1),  0, ':k', 'HandleVisibility','off', 'YLimInclude','off');
yline(ax(1), 30, '--', 'Color',[0.90 0.50 0.10], 'LineWidth',1.0, 'DisplayName','Ventana \pm30°', 'YLimInclude','off');
yline(ax(1),-30, '--', 'Color',[0.90 0.50 0.10], 'HandleVisibility','off', 'YLimInclude','off');
yline(ax(1), 15, ':',  'Color',[0.15 0.65 0.35], 'LineWidth',1.0, 'DisplayName','Captura \pm15°', 'YLimInclude','off');
yline(ax(1),-15, ':',  'Color',[0.15 0.65 0.35], 'HandleVisibility','off', 'YLimInclude','off');
ylim(ax(1), [-35 35]);

hSatPos = yline(ax(4), uLimCap, '--', 'Color',[0.85 0.20 0.20], 'DisplayName','Sat. Control', 'YLimInclude','off');
hSatNeg = yline(ax(4),-uLimCap, '--', 'Color',[0.85 0.20 0.20], 'HandleVisibility','off', 'YLimInclude','off');
ylim(ax(4), [-uLimCap-1, uLimCap+1]);

hy  = animatedline(ax(1),'Color',[0.05 0.45 0.85],'LineWidth',1.5,'DisplayName','y (encoder)');
hx1 = animatedline(ax(1),'Color',[0.85 0.22 0.22],'LineWidth',1.3,'DisplayName','x_1 (est)');
hx2 = animatedline(ax(2),'Color',[0.85 0.22 0.22],'LineWidth',1.4);
hx3 = animatedline(ax(3),'Color',[0.10 0.60 0.35],'LineWidth',1.4);
hu  = animatedline(ax(4),'Color',[0.15 0.18 0.24],'LineWidth',1.5);
legend(ax(1),'Location','northeast','Orientation','horizontal','FontSize',7.8);

% ==================== GRAFICAS TAB 2: ERROR e[k], INTEGRADOR v[k] Y u[k] ====================
axErrPos = {[0.08 0.695 0.89 0.245], ...
            [0.08 0.380 0.89 0.245], ...
            [0.08 0.065 0.89 0.245]};
axErrTit = {'Error de Seguimiento e[k] = r - y[k] [^\circ]   (r = 0^\circ)', ...
            'Estado del Integrador v[k] [rad]', ...
            'Esfuerzo de Control u[k] y Accion Integral u_I[k] = K_I \cdot v[k] [V]'};

axErr = gobjects(3,1);
for i = 1:3
    axErr(i) = axes('Parent',tabError,'Position',axErrPos{i},'Color',[0.99 0.99 1.0], ...
                    'Box','on','FontSize',8.5,'XColor',C.text,'YColor',C.text);
    hold(axErr(i),'on'); grid(axErr(i),'on');
    axErr(i).GridAlpha = 0.18;
    xlim(axErr(i), [0 15]);
    title(axErr(i),axErrTit{i},'FontSize',9.2,'FontWeight','bold','Color',C.text);
end
xlabel(axErr(3),'Tiempo [s]','FontSize',8.8,'Color',C.muted);

yline(axErr(1),  0, ':k', 'HandleVisibility','off', 'YLimInclude','off');
yline(axErr(1), 15, ':',  'Color',[0.15 0.65 0.35], 'LineWidth',1.0, 'DisplayName','Banda \pm15°', 'YLimInclude','off');
yline(axErr(1),-15, ':',  'Color',[0.15 0.65 0.35], 'HandleVisibility','off', 'YLimInclude','off');
yline(axErr(1), 30, '--', 'Color',[0.90 0.50 0.10], 'LineWidth',1.0, 'DisplayName','Limite \pm30°', 'YLimInclude','off');
yline(axErr(1),-30, '--', 'Color',[0.90 0.50 0.10], 'HandleVisibility','off', 'YLimInclude','off');
ylim(axErr(1), [-35 35]);

yline(axErr(2), 0, ':k', 'HandleVisibility','off', 'YLimInclude','off');
ylim(axErr(2), [-1 1]);

hSatPos2 = yline(axErr(3), uLimCap, '--', 'Color',[0.85 0.20 0.20], 'DisplayName','Sat. \pmUC', 'YLimInclude','off');
hSatNeg2 = yline(axErr(3),-uLimCap, '--', 'Color',[0.85 0.20 0.20], 'HandleVisibility','off', 'YLimInclude','off');
yline(axErr(3), 0, ':k', 'HandleVisibility','off', 'YLimInclude','off');
ylim(axErr(3), [-uLimCap-1, uLimCap+1]);

he  = animatedline(axErr(1),'Color',[0.78 0.16 0.36],'LineWidth',1.6,'DisplayName','e[k] = -y[k]');
hv  = animatedline(axErr(2),'Color',[0.42 0.24 0.72],'LineWidth',1.5,'DisplayName','v[k] (integrador)');
hu2 = animatedline(axErr(3),'Color',[0.15 0.18 0.24],'LineWidth',1.6,'DisplayName','u[k] total');
hui = animatedline(axErr(3),'Color',[0.05 0.55 0.45],'LineWidth',1.4,'DisplayName','u_I[k] = K_I \cdot v[k]');

legend(axErr(1),'Location','northeast','Orientation','horizontal','FontSize',7.8);
legend(axErr(3),'Location','northeast','Orientation','horizontal','FontSize',7.8);

% --- Barra Inferior de Eventos ---
pLog = uipanel(mainArea,'Units','normalized','Position',[0 0 1 0.052], ...
               'BackgroundColor',C.card,'BorderType','line','HighlightColor',C.border);

uicontrol(pLog,'Style','text','String','EVENTO:', ...
          'Units','normalized','Position',[0.015 0.18 0.08 0.62], ...
          'FontSize',8.5,'FontWeight','bold','HorizontalAlignment','left', ...
          'BackgroundColor',C.card,'ForegroundColor',C.muted);

lblEvento = uicontrol(pLog,'Style','text','String','Buscando placa Arduino...', ...
                      'Units','normalized','Position',[0.10 0.18 0.88 0.62], ...
                      'FontSize',8.8,'HorizontalAlignment','left', ...
                      'BackgroundColor',C.card,'ForegroundColor',C.text);

% =========================================================================
% AUTOCONEXION AL INICIAR (si hay puerto disponible)
% =========================================================================
puertosInit = listaPuertos();
if ~startsWith(puertosInit{1}, '(')
    drawnow;
    conectar();
else
    registrarEvento('Conecta el Arduino por USB y pulsa "Refrescar" -> "Conectar".', false);
end

% =========================================================================
% FUNCIONES DE COMUNICACION Y TIEMPO REAL
% =========================================================================
    function p = crearTarjeta(parent, posNorm, titulo)
        p = uipanel(parent,'Title',['  ' titulo '  '],'Units','normalized', ...
                    'Position',posNorm,'FontSize',8.2,'FontWeight','bold', ...
                    'BackgroundColor',C.card,'ForegroundColor',C.muted, ...
                    'BorderType','line','HighlightColor',C.border);
    end

    function cb = crearCallbackParam(pref, hEd)
        cb = @(~,~) enviarParamIndividual(pref, hEd);
    end

    function cb = crearCallbackPreset(vVal)
        cb = @(~,~) aplicarPresetV(vVal);
    end

    function lista = listaPuertos()
        raw = serialportlist("available");
        if isempty(raw)
            lista = {'(sin puertos)'};
            return;
        end
        if ismac
            cu = raw(startsWith(raw, "/dev/cu."));
            if ~isempty(cu), raw = cu; end
            usb = raw(contains(raw, ["usbmodem", "usbserial", "wchusb"], 'IgnoreCase', true));
            otros = raw(~contains(raw, ["usbmodem", "usbserial", "wchusb"], 'IgnoreCase', true));
            raw = [usb, otros];
        end
        lista = cellstr(raw);
    end

    function conectar(~,~)
        if ~isempty(s), desconectar(); return; end
        lista = get(pp,'String');
        puerto = lista{get(pp,'Value')};
        if startsWith(puerto,'(')
            registrarEvento('No hay puertos USB disponibles. Revisa el cable.', true);
            return;
        end
        try
            detenerTimer();
            s = serialport(puerto, 115200, 'Timeout', 0.2);
            configureTerminator(s, "LF");
            set(lblConn,'String','Iniciando placa (1.8 s)...');
            set(lblEstado,'String','CONECTANDO...','BackgroundColor',C.warning,'ForegroundColor',C.text);
            drawnow;
            pause(1.8);

            tmr = timer('ExecutionMode','fixedSpacing', ...
                        'Period',0.03, ...
                        'BusyMode','drop', ...
                        'TimerFcn',@pollSerial);
            start(tmr);

            set(bc,'String','Desconectar','BackgroundColor',C.warning);
            set(lblConn,'String',sprintf('En vivo: %s  |  115200 baud', puerto));
            actualizarPermisosUI(0);
            registrarEvento("Telemetria en tiempo real activa en " + puerto, false);
        catch err
            s = [];
            set(lblConn,'String','Error de conexion');
            set(lblEstado,'String','ERROR DE PUERTO','BackgroundColor',C.danger,'ForegroundColor',C.dangerTx);
            registrarEvento("Error: " + string(err.message), true);
        end
    end

    function detenerTimer()
        if ~isempty(tmr) && isvalid(tmr)
            stop(tmr);
            delete(tmr);
        end
        tmr = [];
    end

    function desconectar()
        detenerTimer();
        if ~isempty(s)
            try, writeline(s, "S"); end %#ok<TRYNC>
            delete(s);
            s = [];
        end
        estActual = -1;
        set(bc,'String','Conectar','BackgroundColor',C.primary);
        set(lblConn,'String','Desconectado  |  115200 baud');
        set(lblEstado,'String','DESCONECTADO','BackgroundColor',[0.88 0.90 0.93],'ForegroundColor',C.text);
        for k = 1:4
            set(kpiVal(k),'String',kpiInit{k},'BackgroundColor',C.card,'ForegroundColor',C.text);
        end
        actualizarPermisosUI(-1);
        registrarEvento('Puerto serie desconectado.', false);
    end

    function pollSerial(~,~)
        if isempty(s) || ~isvalid(s), return; end
        if s.NumBytesAvailable <= 0, return; end

        huboDatos = false;
        ultimoV   = [];
        tBatch    = [];
        yBatch    = [];
        eBatch    = [];
        x1Batch   = [];
        x2Batch   = [];
        x3Batch   = [];
        uBatch    = [];
        vBatch    = [];
        uiBatch   = [];

        while s.NumBytesAvailable > 0
            linea = strtrim(readline(s));
            if strlength(linea) == 0, continue; end

            if startsWith(linea, ["#","T,"])
                procesarMensajeTexto(linea);
                continue;
            end

            v = sscanf(linea, '%f,')';
            if numel(v) < 7, continue; end
            if numel(v) == 7, v(8) = NaN; end

            D(end+1,:) = v(1:8); %#ok<AGROW>
            ultimoV    = v(1:8);
            huboDatos  = true;

            yDeg = wrap(v(3)) * r2d;
            tBatch(end+1)  = v(1) * T;        %#ok<AGROW>
            yBatch(end+1)  = yDeg;            %#ok<AGROW>
            eBatch(end+1)  = -yDeg;           %#ok<AGROW>
            x1Batch(end+1) = v(5) * r2d;      %#ok<AGROW>
            x2Batch(end+1) = v(6) * r2d;      %#ok<AGROW>
            x3Batch(end+1) = v(7) * r2d;      %#ok<AGROW>
            uBatch(end+1)  = v(4);            %#ok<AGROW>
            vBatch(end+1)  = v(8);            %#ok<AGROW>
            uiBatch(end+1) = kiActual * v(8); %#ok<AGROW>
        end

        if ~huboDatos, return; end

        est = round(ultimoV(2));
        actualizarBadgeEstado(est);

        angDeg = yBatch(end);
        errDeg = eBatch(end);
        velDeg = x2Batch(end);
        wRueda = x3Batch(end);
        volt   = uBatch(end);
        vInt   = vBatch(end);

        set(kpiVal(1),'String',sprintf('%+.1f° | e:%+.1f°', angDeg, errDeg));
        if abs(angDeg) <= 15
            set(kpiVal(1),'BackgroundColor',C.success,'ForegroundColor',C.text);
        elseif abs(angDeg) <= 30
            set(kpiVal(1),'BackgroundColor',C.warning,'ForegroundColor',C.text);
        else
            set(kpiVal(1),'BackgroundColor',C.card,'ForegroundColor',C.text);
        end

        if isnan(velDeg)
            set(kpiVal(2),'String','--- °/s');
            set(kpiVal(3),'String','--- °/s');
        else
            set(kpiVal(2),'String',sprintf('%+6.1f °/s', velDeg));
            set(kpiVal(3),'String',sprintf('%+6.0f °/s', wRueda));
        end

        if isnan(vInt)
            set(kpiVal(4),'String',sprintf('%+5.2f V', volt));
        else
            set(kpiVal(4),'String',sprintf('%+.2f V | v:%+.2f', volt, vInt));
        end
        if abs(volt) >= (uLimCap - 0.05) && est == 4
            set(kpiVal(4),'BackgroundColor',C.danger,'ForegroundColor',C.dangerTx);
        else
            set(kpiVal(4),'BackgroundColor',C.card,'ForegroundColor',C.text);
        end

        nMuestras = size(D, 1);
        set(lblMuestras,'String',sprintf('Muestras: %d | T = %.3f s', nMuestras, T));

        if pausado, return; end

        % Tab 1: Estados y Planta
        addpoints(hy,  tBatch, yBatch);
        addpoints(hx1, tBatch, x1Batch);
        addpoints(hx2, tBatch, x2Batch);
        addpoints(hx3, tBatch, x3Batch);
        addpoints(hu,  tBatch, uBatch);

        % Tab 2: Error e[k], Integrador v[k] y Control u[k]
        addpoints(he,  tBatch, eBatch);
        addpoints(hv,  tBatch, vBatch);
        addpoints(hu2, tBatch, uBatch);
        addpoints(hui, tBatch, uiBatch);

        actualizarLimitesGraficas(tBatch(end));
        drawnow limitrate;
    end

    function actualizarLimitesGraficas(tActual)
        if vista15s
            xFin = max(15, tActual);
            xIni = max(0, xFin - 15);
        else
            xFin = max(5, tActual);
            xIni = 0;
        end
        for k = 1:4, xlim(ax(k),    [xIni, xFin]); end
        for k = 1:3, xlim(axErr(k), [xIni, xFin]); end

        if ~autoEscalaY || isempty(D), return; end

        tAll = D(:,1) * T;
        idx  = (tAll >= xIni) & (tAll <= xFin);
        if ~any(idx), return; end

        % Tab 1: Estados y Planta
        yVis = [wrap(D(idx,3))*r2d; D(idx,5)*r2d];
        aplicarRangoY(ax(1), yVis, 4.0);
        aplicarRangoY(ax(2), D(idx,6)*r2d, 10.0);
        aplicarRangoY(ax(3), D(idx,7)*r2d, 50.0);
        aplicarRangoY(ax(4), D(idx,4), 1.0);

        % Tab 2: Error e[k], Integrador v[k] y u[k]
        eVis = -wrap(D(idx,3)) * r2d;
        aplicarRangoY(axErr(1), eVis, 4.0);
        aplicarRangoY(axErr(2), D(idx,8), 0.2);
        uVis = [D(idx,4); kiActual * D(idx,8)];
        aplicarRangoY(axErr(3), uVis, 1.0);
    end

    function aplicarRangoY(hAx, vals, spanMin)
        vals = vals(~isnan(vals));
        if isempty(vals), return; end
        vMin = min(vals);
        vMax = max(vals);
        span = vMax - vMin;
        if span < spanMin
            mid  = 0.5 * (vMin + vMax);
            vMin = mid - 0.5 * spanMin;
            vMax = mid + 0.5 * spanMin;
            span = spanMin;
        end
        pad = 0.12 * span;
        ylim(hAx, [vMin - pad, vMax + pad]);
    end

    function alCambiarTabGraficas(~,~)
        if ~isempty(D)
            actualizarLimitesGraficas(D(end,1)*T);
            drawnow limitrate;
        end
    end

    function enviar(cmdStr)
        if ~isempty(s) && isvalid(s)
            writeline(s, cmdStr);
        end
    end

    function enviarParamIndividual(prefijo, hEdit)
        valStr = strtrim(string(get(hEdit,'String')));
        vNum   = str2double(valStr);
        if strcmp(prefijo,'UC=') && ~isnan(vNum) && vNum > 0
            uLimCap        = vNum;
            hSatPos.Value  =  uLimCap;
            hSatNeg.Value  = -uLimCap;
            hSatPos2.Value =  uLimCap;
            hSatNeg2.Value = -uLimCap;
        elseif strcmp(prefijo,'KI=') && ~isnan(vNum)
            kiActual = vNum;
        end
        enviar(prefijo + valStr);
    end

    function enviarTodosParametros(~,~)
        for idx = 1:size(paramSpecs, 1)
            enviarParamIndividual(paramSpecs{idx,3}, edParam(idx));
            pause(0.03);
        end
        registrarEvento('Parametros K1, K2, K3, KI, UC y DZ enviados al controlador.', false);
    end

    function aplicarPresetV(v)
        set(ev,'String',num2str(v));
        enviar("M" + string(v));
    end

    function limpiar(~,~)
        D = zeros(0, 8);
        clearpoints(hy);  clearpoints(hx1); clearpoints(hx2);
        clearpoints(hx3); clearpoints(hu);
        clearpoints(he);  clearpoints(hv);  clearpoints(hu2); clearpoints(hui);

        for k = 1:4, xlim(ax(k),    [0 15]); end
        for k = 1:3, xlim(axErr(k), [0 15]); end

        ylim(ax(1), [-35 35]);
        ylim(ax(2), [-10 10]);
        ylim(ax(3), [-50 50]);
        ylim(ax(4), [-uLimCap-1, uLimCap+1]);

        ylim(axErr(1), [-35 35]);
        ylim(axErr(2), [-1 1]);
        ylim(axErr(3), [-uLimCap-1, uLimCap+1]);

        set(lblMuestras,'String',sprintf('Muestras: 0 | T = %.3f s', T));
        drawnow limitrate;
    end

    function arrancar(cmdStr)
        limpiar();
        enviar(cmdStr);
    end

    function alternarVentana(~,~)
        vista15s = ~vista15s;
        if vista15s
            set(btnWin,'String','Vista: Ultimos 15 s','BackgroundColor',C.primary);
        else
            set(btnWin,'String','Vista: Todo el ensayo','BackgroundColor',C.card);
        end
        if ~isempty(D)
            actualizarLimitesGraficas(D(end,1)*T);
            drawnow limitrate;
        end
    end

    function alternarAutoEscala(~,~)
        autoEscalaY = ~autoEscalaY;
        if autoEscalaY
            set(btnAutoY,'String','Auto-escala Y: ON','BackgroundColor',C.primary,'FontWeight','bold');
            if ~isempty(D)
                actualizarLimitesGraficas(D(end,1)*T);
                drawnow limitrate;
            end
        else
            set(btnAutoY,'String','Auto-escala Y: OFF','BackgroundColor',C.card,'FontWeight','normal');
        end
    end

    function alternarPausa(~,~)
        pausado = ~pausado;
        if pausado
            set(btnPausa,'String','Reanudar Grafica','BackgroundColor',C.warning,'FontWeight','bold');
            registrarEvento('Graficas pausadas (el Arduino sigue ejecutando el control).', false);
        else
            set(btnPausa,'String','Pausar Grafica','BackgroundColor',C.card,'FontWeight','normal');
            registrarEvento('Visualizacion en vivo reanudada.', false);
        end
    end

    function registrarEvento(msg, esAlerta)
        hora = string(datetime("now","Format","HH:mm:ss"));
        set(lblEvento,'String',"[" + hora + "]  " + msg);
        if esAlerta
            set(lblEvento,'ForegroundColor',C.dangerTx);
        else
            set(lblEvento,'ForegroundColor',C.text);
        end
    end

    function procesarMensajeTexto(linea)
        if startsWith(linea, "T,")
            tVal = str2double(extractAfter(linea, "T,"));
            if ~isnan(tVal) && tVal > 0
                T = tVal;
                set(lblMuestras,'String',sprintf('Muestras: %d | T = %.3f s', size(D,1), T));
            end
        elseif startsWith(linea, "#")
            disp(linea);
            esErr = contains(linea, ["#ERR", "#AVISO", "caida", "fuera de rango"]);
            registrarEvento(linea, esErr);
        end
    end

    function actualizarPermisosUI(est)
        conectado = (est >= 0);
        enParado  = (est == 0);
        enListo   = (est == 0 || est == 5);
        enSwing   = (est == 3 || est == 2);

        set(btnStop,   'Enable', onOff(conectado));
        set(btnStopSW, 'Enable', onOff(conectado));
        if enSwing
            set(btnStopSW,'BackgroundColor',C.danger,'ForegroundColor',C.dangerTx);
        else
            set(btnStopSW,'BackgroundColor',C.warning,'ForegroundColor',C.text);
        end

        set([btnCalB, btnCalA, btnInv, btnFijar], 'Enable', onOff(enParado));
        set([btnMan; btnPre], 'Enable', onOff(est == 0 || est == 1));
        set([btnGS, btnGC, btnG], 'Enable', onOff(enListo));
        set([btnParam; btnSetAll], 'Enable', onOff(conectado));
    end

    function str = onOff(cond)
        if cond, str = 'on'; else, str = 'off'; end
    end

    function actualizarBadgeEstado(est)
        if est == estActual, return; end
        estActual = est;
        actualizarPermisosUI(est);
        switch est
            case 0
                set(lblEstado,'String','PARADO  (u = 0 V)','BackgroundColor',[0.88 0.90 0.93],'ForegroundColor',C.text);
            case 1
                set(lblEstado,'String','MANUAL  (Lazo abierto)','BackgroundColor',C.warning,'ForegroundColor',C.text);
            case 2
                set(lblEstado,'String','RECUPERACION  (Retorno controlado)','BackgroundColor',C.warning,'ForegroundColor',C.text);
            case 3
                set(lblEstado,'String','SWING-UP EN CURSO','BackgroundColor',C.primary,'ForegroundColor',C.text);
            case 4
                set(lblEstado,'String','ESTABILIZANDO  (Control activo)','BackgroundColor',C.success,'ForegroundColor',C.text);
            case 5
                set(lblEstado,'String','CAPTURA: SWING-UP DETENIDO (u=0)','BackgroundColor',[0.76 0.95 0.90],'ForegroundColor',C.text);
            case 6
                set(lblEstado,'String','FIJANDO ANGULO...','BackgroundColor',[0.92 0.86 0.98],'ForegroundColor',C.text);
            case 7
                set(lblEstado,'String','FIJADO: SUELTA EL PENDULO','BackgroundColor',C.warning,'ForegroundColor',C.text);
            case 8
                set(lblEstado,'String','GRABANDO CAIDA LIBRE (u=0)','BackgroundColor',C.danger,'ForegroundColor',C.dangerTx);
        end
    end

    function teclaRapida(~, evKey)
        if strcmp(evKey.Key, 'escape') && ~isempty(s)
            enviar("S");
            registrarEvento('Parada de emergencia activada por tecla ESC.', true);
        end
    end

    function guardar(~,~)
        S.D     = D;
        S.T     = T;
        S.cols  = {'k', 'est', 'y', 'u', 'x1', 'x2', 'x3', 'v'};
        if ~isempty(D)
            S.e_deg = -wrap(D(:,3)) * r2d;
            S.ui_V  = kiActual * D(:,8);
        else
            S.e_deg = zeros(0,1);
            S.ui_V  = zeros(0,1);
        end
        fn = "rwip_" + string(datetime("now","Format","yyyyMMdd_HHmmss")) + ".mat";
        save(fn, '-struct', 'S');
        registrarEvento("Telemetria exportada a " + fn, false);
    end

    function cerrar(~,~)
        desconectar();
        delete(f);
    end
end