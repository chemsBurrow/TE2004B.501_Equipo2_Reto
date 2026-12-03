%{
 * Archivo: brazo.m
 * Descripción: Controla el brazo robótico UFACTORY Lite 6 mediante
 * MATLAB y el xArm Python SDK para el ensamblaje del
 * rompecabezas. 
 * Autores:
 * [Santiago Alejandro Muradás Ramírez, A01739610]
 * [Adolfo Rodríguez Rodríguez, A01739189]
 * [Juliana López Carbonell, A01739515]
 *
 * Fecha: [01/12/2026]
%}

clear; clc;

%% 1. CONFIGURACIÓN THINGSPEAK Y ROBOT
channelID  = 3603656;              
readAPIKey = 'P0EG114SNEG5N6M3';     

z_segura = 150;
z_agarre = 83;

pyenv('Version', '/Users/adol/lite6_projects/lite6_env/bin/python3', 'ExecutionMode', 'OutOfProcess');
ip = '192.168.1.157';
arm = py.xarm.wrapper.XArmAPI(ip);
arm.motion_enable(true);
arm.set_mode(int32(0));
arm.set_state(int32(0));

%% 2. ESPERAR NUEVO LOTE DESDE LA RASPBERRY PI 5
esperar_lote_nuevo = false; % false = ejecuta el último lote ya subido | true = espera uno futuro

if isempty(readAPIKey)
    url = sprintf('https://api.thingspeak.com/channels/%d/feeds/last.json', channelID);
else
    url = sprintf('https://api.thingspeak.com/channels/%d/feeds/last.json?api_key=%s', channelID, readAPIKey);
end

if esperar_lote_nuevo
    dato_inicial = webread(url);
    if isfield(dato_inicial, 'field1') && ~isempty(dato_inicial.field1)
        ultimo_job_id = string(dato_inicial.field1);
    else
        ultimo_job_id = "";
    end

    fprintf('Esperando coordenadas NUEVAS desde Raspberry Pi 5 (Último Job ID: %s)...\n', ultimo_job_id);

    while true
        pause(3);
        data = webread(url);
        if isfield(data, 'field1') && ~isempty(data.field1)
            job_actual = string(data.field1);
            if job_actual ~= ultimo_job_id
                fprintf('\n¡Nuevo lote recibido! Job ID: %s\n', job_actual);
                break;
            end
        end
    end
else
    data = webread(url);
    if ~isfield(data, 'field1') || isempty(data.field1) || isempty(data.field2)
        error('No hay datos válidos en ThingSpeak. Verifica que vision_rpi haya subido el lote (Entry ID > 0) y que readAPIKey sea correcta.');
    end
    fprintf('Leyendo último lote disponible en ThingSpeak | Job ID: %s\n', string(data.field1));
end
%% 3. DECODIFICAR VECTORES DE COORDENADAS Y ÁNGULOS
xs_orig = str2double(strsplit(string(data.field2), ','));
ys_orig = str2double(strsplit(string(data.field3), ','));
xs_dest = str2double(strsplit(string(data.field4), ','));
ys_dest = str2double(strsplit(string(data.field5), ','));
giros   = str2double(strsplit(string(data.field6), ','));

num_piezas = numel(xs_orig);
fprintf('Total de piezas a colocar: %d\n', num_piezas);

%% 4. EJECUTAR MOVIMIENTOS DEL BRAZO LITE 6
arm.open_lite6_gripper();

for k = 1:num_piezas
    x_dest  = xs_orig(k);
    y_dest  = ys_orig(k);
    x_dest0 = xs_dest(k);
    y_dest0 = ys_dest(k);
    giro_j6 = giros(k);

    fprintf('--- Pieza #%d de %d | Origen: (%.2f, %.2f) -> Destino: (%.2f, %.2f) | J6: %.1f deg ---\n', ...
        k, num_piezas, x_dest, y_dest, x_dest0, y_dest0, giro_j6);

    % 1) Acercarse por arriba
    arm.set_position(pyargs('x', x_dest, 'y', y_dest, 'z', z_segura, ...
        'roll', 180, 'pitch', 0, 'yaw', 0, 'speed', int32(200), 'wait', true, 'radius', int32(5)));

    % 2) Bajar a la pieza
    arm.set_position(pyargs('x', x_dest, 'y', y_dest, 'z', z_agarre, ...
        'roll', 180, 'pitch', 0, 'yaw', 0, 'speed', int32(200), 'wait', true, 'radius', int32(5)));
    pause(1);

    arm.close_lite6_gripper();
    pause(1);

    % 3) Subir con la pieza manteniendo yaw = 0
    arm.set_position(pyargs('x', x_dest, 'y', y_dest, 'z', z_segura, ...
        'roll', 180, 'pitch', 0, 'yaw', 0, 'speed', int32(200), 'wait', true, 'radius', int32(5)));

    % 4) Llevar a destino SIN rotar todavía
    arm.set_position(pyargs('x', x_dest0, 'y', y_dest0, 'z', z_segura, ...
        'roll', 180, 'pitch', 0, 'yaw', 0, 'speed', int32(200), 'wait', true, 'radius', int32(10)));

    % 5) Rotar muñeca J6 (relativo)
    arm.set_servo_angle(pyargs('servo_id', int32(6), 'angle', giro_j6, ...
        'relative', true, 'speed', int32(200), 'wait', true));
    pause(0.3);

    % 6) Bajar a dejar la pieza manteniendo el yaw dejado por J6
    pose_actual = arm.get_position();
    yaw_actual = double(pose_actual{2}{6});

    arm.set_position(pyargs('x', x_dest0, 'y', y_dest0, 'z', z_agarre, ...
        'roll', 180, 'pitch', 0, 'yaw', yaw_actual, 'speed', int32(100), 'wait', true, 'radius', int32(10)));

    arm.open_lite6_gripper();
    pause(0.5);
    arm.stop_lite6_gripper();
    pause(0.5);

    % 7) Subir recto manteniendo yaw_actual
    arm.set_position(pyargs('x', x_dest0, 'y', y_dest0, 'z', z_segura, ...
        'roll', 180, 'pitch', 0, 'yaw', yaw_actual, 'speed', int32(100), 'wait', true, 'radius', int32(5)));
    pause(0.3);

    % 8) Regresar J6 exactamente por donde vino (-giro_j6)
    arm.set_servo_angle(pyargs('servo_id', int32(6), 'angle', -giro_j6, ...
        'relative', true, 'speed', int32(100), 'wait', true));
    pause(0.3);
end

% 9) Regresar a casa tras colocar todas las piezas
arm.set_position(pyargs('x', 100, 'y', 0, 'z', 150, ... 
    'roll', 180, 'pitch', 0, 'yaw', 0, 'speed', int32(100), 'wait', true, 'radius', int32(10)));
pause(0.5);

arm.disconnect();
fprintf('¡Ensamblaje completado!\n');
