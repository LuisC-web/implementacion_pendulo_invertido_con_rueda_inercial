function pruebas_motor()
    delete(timerfind); delete(serialportfind);

    GRADOS_PULSO = 360.0 / (600 * 4);
    s = []; tmr = [];
    st = struct('conectado', false, 'activa', false, 'esperando', false, ...
        'supero200', false, 'opcion', 3, 't0', NaN, 'ultV', -999, ...
        't', [], 'v', [], 'ang', []);

    %% INTERFAZ COMPACTA (760 x 400)
    fig = uifigure('Name', 'Control Motor (4X)', 'Position', [200 150 760 400], ...
        'Color', [0.96 0.96 0.96], 'CloseRequestFcn', @cerrarApp);

    pnl = uipanel(fig, 'Title', 'Control y Conexión', 'Position', [10 10 320 380], 'FontWeight', 'bold');

    % Conexión Serial
    ddPuerto = uidropdown(pnl, 'Items', listarPuertos(), 'Position', [10 324 88 24]);
    btnRef   = uibutton(pnl, 'Text', '↻', 'Position', [102 324 28 24], ...
        'ButtonPushedFcn', @(~,~) set(ddPuerto, 'Items', listarPuertos()));
    btnCon   = uibutton(pnl, 'Text', 'Conectar', 'Position', [135 324 175 24], ...
        'FontWeight', 'bold', 'BackgroundColor', [0.15 0.5 0.85], 'FontColor', 'w', ...
        'ButtonPushedFcn', @toggleConexion);

    % Ángulo y Referencia
    lblAng = uilabel(pnl, 'Text', '0.00 °', 'Position', [10 280 185 36], ...
        'FontSize', 24, 'FontWeight', 'bold', 'FontColor', [0 0.35 0.75]);
    btn180 = uibutton(pnl, 'Text', 'Set 180°', 'Position', [200 284 110 28], ...
        'FontWeight', 'bold', 'Enable', 'off', 'ButtonPushedFcn', @setear180);

    % Modos de Prueba
    bg = uibuttongroup(pnl, 'Title', 'Prueba', 'Position', [10 184 300 90], ...
        'SelectionChangedFcn', @cambiarModo);
    uiradiobutton(bg, 'Text', '1: Caída Libre (0V al cruzar 200°)', 'Position', [8 50 284 20], 'Tag', '1');
    uiradiobutton(bg, 'Text', '2: Voltaje Constante', 'Position', [8 28 284 20], 'Tag', '2');
    rb3 = uiradiobutton(bg, 'Text', '3: 0V (3s) → Escalón 3V (8s) → 0V', 'Position', [8 6 284 20], 'Tag', '3');
    bg.SelectedObject = rb3;

    % Parámetros (Cuadrícula 2x2)
    uilabel(pnl, 'Text', 'Volt (V):', 'Position', [10 152 55 22]);
    edtVolt = uieditfield(pnl, 'numeric', 'Value', 3.0, 'Limits', [-12 12], ...
        'Position', [68 152 65 22], 'ValueChangedFcn', @actResumen);

    uilabel(pnl, 'Text', '0V Ini (s):', 'Position', [155 152 65 22]);
    edtIni  = uieditfield(pnl, 'numeric', 'Value', 3.0, 'Limits', [0 600], ...
        'Position', [225 152 85 22], 'ValueChangedFcn', @actResumen);

    uilabel(pnl, 'Text', 'Escalón (s):', 'Position', [10 122 68 22]);
    edtEsc  = uieditfield(pnl, 'numeric', 'Value', 8.0, 'Limits', [0.1 600], ...
        'Position', [80 122 53 22], 'ValueChangedFcn', @actResumen);

    uilabel(pnl, 'Text', 'T.Total (s):', 'Position', [155 122 68 22], 'FontWeight', 'bold');
    edtDur  = uieditfield(pnl, 'numeric', 'Value', 20.0, 'Limits', [0.5 3600], ...
        'Position', [225 122 85 22], 'ValueChangedFcn', @actResumen);

    lblPerfil = uilabel(pnl, 'Text', '', 'Position', [10 96 300 20], ...
        'FontSize', 10.5, 'FontWeight', 'bold', 'FontColor', [0.15 0.35 0.6]);
    actResumen();

    % Botones de Ejecución
    btnRun  = uibutton(pnl, 'Text', '▶ INICIAR', 'Position', [10 48 125 36], ...
        'FontWeight', 'bold', 'BackgroundColor', [0.2 0.65 0.3], 'FontColor', 'w', ...
        'Enable', 'off', 'ButtonPushedFcn', @iniciar);
    btnStop = uibutton(pnl, 'Text', '■ PARAR', 'Position', [140 48 95 36], ...
        'FontWeight', 'bold', 'BackgroundColor', [0.85 0.25 0.25], 'FontColor', 'w', ...
        'Enable', 'off', 'ButtonPushedFcn', @detener);
    btnExp  = uibutton(pnl, 'Text', 'Exportar', 'Position', [240 48 70 36], ...
        'FontWeight', 'bold', 'ButtonPushedFcn', @(~,~) exportar('Exportación manual'));

    lblEst = uilabel(pnl, 'Text', 'Estado: Desconectado', 'Position', [10 12 300 24], ...
        'FontColor', [0.7 0.2 0.1], 'FontWeight', 'bold');

    % Gráficas
    pnlG = uipanel(fig, 'Title', 'Medición en Vivo', 'Position', [340 10 410 380], 'FontWeight', 'bold');
    axAng  = uiaxes(pnlG, 'Position', [12 188 386 162]); title(axAng, 'Ángulo (°)'); grid(axAng, 'on');
    linAng = animatedline(axAng, 'Color', [0 0.35 0.75], 'LineWidth', 1.5);

    axVolt  = uiaxes(pnlG, 'Position', [12 14 386 162]); title(axVolt, 'Voltaje (V)');
    xlabel(axVolt, 'Tiempo (s)'); grid(axVolt, 'on');
    linVolt = animatedline(axVolt, 'Color', [0.85 0.2 0.2], 'LineWidth', 1.5);

    %% FUNCIONES
    function lista = listarPuertos()
        p = serialportlist("available");
        if isempty(p), lista = {'Sin puertos'}; else, lista = cellstr(p); end
    end

    function actResumen(~, ~)
        t1 = edtIni.Value; t2 = t1 + edtEsc.Value; tf = edtDur.Value; v = edtVolt.Value;
        if st.opcion == 3
            lblPerfil.Text = sprintf('0V(0-%.1fs) → %.1fV(%.1f-%.1fs) → 0V(%.1f-%.1fs)', t1, v, t1, t2, t2, tf);
        elseif st.opcion == 2
            lblPerfil.Text = sprintf('Constante: %.1fV durante %.1fs', v, tf);
        else
            lblPerfil.Text = sprintf('Caída libre: 0V durante %.1fs', tf);
        end
    end

    function toggleConexion(~, ~)
        if ~st.conectado
            puerto = string(ddPuerto.Value);
            if puerto == "Sin puertos" || puerto == ""
                uialert(fig, 'Conecta el Arduino y presiona ↻.', 'Sin puerto'); return;
            end
            lblEst.Text = "Conectando a " + puerto + "..."; drawnow;
            try
                s = serialport(puerto, 115200, "Timeout", 0.5);
                configureTerminator(s, "LF"); pause(2); flush(s);
                tmr = timer('ExecutionMode', 'fixedRate', 'Period', 0.04, 'TimerFcn', @leerSerial);
                start(tmr);
                st.conectado = true;
                btnCon.Text = 'Desconectar'; btnCon.BackgroundColor = [0.85 0.45 0.1];
                ddPuerto.Enable = 'off'; btnRef.Enable = 'off';
                btn180.Enable = 'on'; btnRun.Enable = 'on'; btnStop.Enable = 'on';
                lblEst.Text = "Conectado (" + puerto + ")"; lblEst.FontColor = [0.1 0.5 0.2];
            catch ME
                uialert(fig, ME.message, 'Error Serial');
            end
        else
            desconectar();
        end
    end

    function desconectar()
        st.activa = false; st.esperando = false; st.conectado = false;
        try stop(tmr); delete(tmr); catch, end
        try writeline(s, "0.00"); pause(0.05); clear s; catch, end
        s = [];
        btnCon.Text = 'Conectar'; btnCon.BackgroundColor = [0.15 0.5 0.85];
        ddPuerto.Enable = 'on'; btnRef.Enable = 'on';
        btn180.Enable = 'off'; btnRun.Enable = 'off'; btnStop.Enable = 'off';
        lblEst.Text = 'Estado: Desconectado'; lblEst.FontColor = [0.7 0.2 0.1];
    end

    function setear180(~, ~)
        writeline(s, "SET180"); lblAng.Text = '180.00 °';
        lblEst.Text = 'Referencia fijada en 180°';
    end

    function cambiarModo(~, ev)
        st.opcion = str2double(ev.NewValue.Tag);
        edtVolt.Enable = matlab.lang.OnOffSwitchState(st.opcion ~= 1);
        edtIni.Enable  = matlab.lang.OnOffSwitchState(st.opcion == 3);
        edtEsc.Enable  = matlab.lang.OnOffSwitchState(st.opcion == 3);
        actResumen();
    end

    function iniciar(~, ~)
        if ~st.conectado || st.activa || st.esperando, return; end
        if st.opcion == 3 && edtDur.Value < (edtIni.Value + edtEsc.Value)
            uialert(fig, 'T.Total debe ser mayor o igual a (0V Ini + Escalón).', 'Tiempo inválido');
            return;
        end
        flush(s);
        st.t = []; st.v = []; st.ang = []; st.t0 = NaN; st.ultV = -999;
        clearpoints(linAng); clearpoints(linVolt);
        btnRun.Enable = 'off'; btn180.Enable = 'off';

        if st.opcion == 1
            writeline(s, "0.00");
            st.esperando = true; st.supero200 = false;
            lblEst.Text = 'Sube brazo > 200° y suelta...';
        else
            st.activa = true;
            v_ini = (st.opcion == 2) * edtVolt.Value;
            writeline(s, sprintf('%.2f', v_ini)); st.ultV = v_ini;
            lblEst.Text = 'Ejecutando prueba...';
        end
    end

    function detener(~, ~)
        if st.conectado, writeline(s, "0.00"); end
        st.activa = false; st.esperando = false;
        if st.conectado, btnRun.Enable = 'on'; btn180.Enable = 'on'; end
        lblEst.Text = 'Detenido manualmente (0V)';
    end

    function leerSerial(~, ~)
        if ~isvalid(fig) || ~st.conectado, return; end
        ultAng = NaN;

        while s.NumBytesAvailable > 0
            ln = strtrim(readline(s));
            if ~startsWith(ln, "<") || ~endsWith(ln, ">"), continue; end
            d = str2double(split(extractBetween(ln, "<", ">"), ','));
            if numel(d) ~= 4 || any(isnan(d)), continue; end
            if mod(d(1), 10000) + d(3) ~= d(4), continue; end

            ang = d(3) * GRADOS_PULSO;
            ultAng = ang;

            if st.esperando
                if ang > 200.0
                    st.supero200 = true; lblEst.Text = '¡Listo! Suelta para iniciar...';
                elseif st.supero200 && ang <= 200.0
                    st.esperando = false; st.activa = true; st.t0 = d(1);
                    lblEst.Text = 'Grabando caída libre...';
                end
            end

            if st.activa
                if isnan(st.t0), st.t0 = d(1); end
                t_act = (d(1) - st.t0) * 1e-6;
                if t_act < 0 || (~isempty(st.t) && t_act <= st.t(end)), continue; end

                st.t(end+1) = t_act; st.v(end+1) = d(2); st.ang(end+1) = ang;
                addpoints(linAng, t_act, ang);
                addpoints(linVolt, t_act, d(2));

                if t_act <= edtDur.Value
                    if st.opcion == 1
                        v_cmd = 0.0;
                    elseif st.opcion == 2
                        v_cmd = edtVolt.Value;
                    else
                        t_ini = edtIni.Value;
                        t_fin = t_ini + edtEsc.Value;
                        if t_act < t_ini
                            v_cmd = 0.0;
                        elseif t_act < t_fin
                            v_cmd = edtVolt.Value;
                        else
                            v_cmd = 0.0;
                        end
                    end
                    if abs(v_cmd - st.ultV) > 0.01
                        writeline(s, sprintf('%.2f', v_cmd));
                        st.ultV = v_cmd;
                    end
                else
                    st.activa = false;
                    writeline(s, "0.00");
                    btnRun.Enable = 'on'; btn180.Enable = 'on';
                    exportar('Prueba completada');
                    return;
                end
            end
        end

        if ~isnan(ultAng)
            lblAng.Text = sprintf('%.2f °', ultAng);
            if st.activa, drawnow limitrate; end
        end
    end

    function exportar(motivo)
        if isempty(st.t)
            uialert(fig, 'No hay datos para exportar.', 'Aviso'); return;
        end
        marca = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss'));
        nombre = sprintf('Prueba%d_%s', st.opcion, marca);
        tiempo = st.t(:); voltaje = st.v(:); angulo = st.ang(:);
        writetable(table(tiempo, voltaje, angulo, ...
            'VariableNames', {'Tiempo_s', 'Voltaje_V', 'Angulo_deg'}), [nombre '.csv']);
        save([nombre '.mat'], 'tiempo', 'voltaje', 'angulo');
        lblEst.Text = "Guardado: " + nombre;
        uialert(fig, sprintf('%s.\nGuardado: %s (.csv / .mat)', motivo, nombre), 'Éxito', 'Icon', 'success');
    end

    function cerrarApp(~, ~)
        desconectar(); delete(fig);
    end
end