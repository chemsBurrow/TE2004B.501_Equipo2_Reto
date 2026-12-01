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

%{
 * 1. Configuración inicial.
 * Descripción: Establece los parámetros de acceso al canal de ThingSpeak,
 * las alturas de operación y la conexión con el brazo robótico
 * mediante el entorno de Python y el xArm Python SDK.
%}

channelID  = 3603656;           % Identificador del canal.
readAPIKey = 'YOUR_READ_API_KEY'; % Clave de lectura del canal.

% Alturas de operación del brazo robótico (mm).
z_segura = 150;
z_agarre = 83;

% Configuración del entorno de Python desde MATLAB.
pyenv('Version', '/Users/adol/lite6_projects/lite6_env/bin/python3', ...
    'ExecutionMode', 'OutOfProcess');

% Conexión con el brazo robótico mediante su dirección IP.
ip = '192.168.1.157';
arm = py.xarm.wrapper.XArmAPI(ip);

% Habilitación del movimiento y configuración del estado del robot.
arm.motion_enable(true);
arm.set_mode(int32(0));
arm.set_state(int32(0));

%{
 * 2. Recepción de datos.
 * Establece la comunicación con ThingSpeak mediante su REST API.
 * Permite recuperar el último lote de coordenadas disponible
 * o esperar la publicación de un nuevo lote.
%}

% false: ejecuta el último lote disponible.
% true: espera la publicación de un nuevo lote.
esperar_lote_nuevo = false;

% Construcción de la URL de consulta dependiendo de si el canal
% requiere una clave de lectura.

if isempty(readAPIKey)
    url = sprintf( ...
        'https://api.thingspeak.com/channels/%d/feeds/last.json', ...
        channelID);
else
    url = sprintf( ...
        'https://api.thingspeak.com/channels/%d/feeds/last.json?api_key=%s', ...
        channelID, readAPIKey);
end

if esperar_lote_nuevo

    % Recuperación del identificador del último lote disponible.
    dato_inicial = webread(url);

    if isfield(dato_inicial, 'field1') && ~isempty(dato_inicial.field1)
        ultimo_job_id = string(dato_inicial.field1);
    else
        ultimo_job_id = "";
    end

    fprintf('Esperando coordenadas NUEVAS desde Raspberry Pi 5 (Último Job ID: %s)...\n', ...
        ultimo_job_id);

    % Consulta periódica del canal hasta detectar un nuevo Job ID.
    while true
        pause(3);
        data = webread(url);

        if isfield(data, 'field1') && ~isempty(data.field1)
            job_actual = string(data.field1);

            if job_actual ~= ultimo_job_id
                fprintf('\n¡Nuevo lote recibido! Job ID: %s\n', ...
                    job_actual);
                break;
            end
        end
    end

else

    % Recuperación directa del último lote almacenado.
    data = webread(url);

    % Validación inicial de los datos recibidos.
    if ~isfield(data, 'field1') || isempty(data.field1) || isempty(data.field2)
        error('No hay datos válidos en ThingSpeak. Verifica que vision_rpi haya subido el lote (Entry ID > 0) y que readAPIKey sea correcta.');
    end

    fprintf('Leyendo último lote disponible en ThingSpeak | Job ID: %s\n', ...
        string(data.field1));
end


%% 3. DECODIFICACIÓN DE COORDENADAS Y ÁNGULOS

%{
 * 3. Decodificación de datos.
 * Recupera los campos del canal de ThingSpeak y convierte
 * las cadenas de texto separadas por comas en vectores numéricos.
%}

xs_orig = str2double(strsplit(string(data.field2), ','));
ys_orig = str2double(strsplit(string(data.field3), ','));
xs_dest = str2double(strsplit(string(data.field4), ','));
ys_dest = str2double(strsplit(string(data.field5), ','));
giros   = str2double(strsplit(string(data.field6), ','));

% Determinación del número de piezas a colocar.
num_piezas = numel(xs_orig);

fprintf('Total de piezas a colocar: %d\n', num_piezas);


%{
 * 4. Algoritmo de ensamblaje.
 * Ejecuta de manera secuencial los movimientos necesarios
 * para manipular cada pieza del rompecabezas.
%}

% Apertura inicial del gripper.
arm.open_lite6_gripper();

for k = 1:num_piezas

    % Extracción de las coordenadas y el ángulo de la pieza actual.
    x_dest  = xs_orig(k);  % Coordenada X de origen.
    y_dest  = ys_orig(k);  % Coordenada Y de origen.
    x_dest0 = xs_dest(k);  % Coordenada X de destino.
    y_dest0 = ys_dest(k);  % Coordenada Y de destino.
    giro_j6 = giros(k);    % Ángulo de rotación en grados.

    fprintf('--- Pieza #%d de %d | Origen: (%.2f, %.2f) -> Destino: (%.2f, %.2f) | J6: %.1f deg ---\n', ...
        k, num_piezas, x_dest, y_dest, x_dest0, y_dest0, giro_j6);


    %{
     * Paso 1. Aproximación.
     * Desplaza el brazo hacia las coordenadas de origen de
     * la pieza, manteniendo la altura de traslado.
    %}

    arm.set_position(pyargs('x', x_dest, 'y', y_dest, 'z', z_segura, ...
        'roll', 180, 'pitch', 0, 'yaw', 0, ...
        'speed', int32(200), 'wait', true, 'radius', int32(5)));


    %{
     * Paso 2. Agarre.
     * Desciende verticalmente hasta la altura de la pieza
     * y acciona el gripper para sujetarla.
    %}

    arm.set_position(pyargs('x', x_dest, 'y', y_dest, 'z', z_agarre, ...
        'roll', 180, 'pitch', 0, 'yaw', 0, ...
        'speed', int32(200), 'wait', true, 'radius', int32(5)));

    pause(1);

    arm.close_lite6_gripper();
    pause(1);


    %{
     * Paso 3. Elevación.
     * Eleva la pieza hasta la altura de traslado,
     * manteniendo la orientación inicial del gripper.
    %}

    arm.set_position(pyargs('x', x_dest, 'y', y_dest, 'z', z_segura, ...
        'roll', 180, 'pitch', 0, 'yaw', 0, ...
        'speed', int32(200), 'wait', true, 'radius', int32(5)));


    %{
     * Paso 4. Traslado.
     * Desplaza la pieza hacia sus coordenadas de destino
     * sin modificar todavía su orientación.
    %}

    arm.set_position(pyargs('x', x_dest0, 'y', y_dest0, 'z', z_segura, ...
        'roll', 180, 'pitch', 0, 'yaw', 0, ...
        'speed', int32(200), 'wait', true, 'radius', int32(10)));


    %{
     * Paso 5. Rotación.
     * Aplica un movimiento angular relativo a la sexta
     * articulación (J6), utilizando el ángulo calculado
     * por el algoritmo de visión computacional.
    %}

    arm.set_servo_angle(pyargs('servo_id', int32(6), 'angle', giro_j6, ...
        'relative', true, 'speed', int32(200), 'wait', true));

    pause(0.3);


    %{
     * Paso 6. Colocación.
     * Recupera la orientación actual del brazo después
     * de la rotación y desciende hasta la altura de colocación.
     * Abre el gripper para liberar la pieza.
    %}

    pose_actual = arm.get_position();
    yaw_actual = double(pose_actual{2}{6});

    arm.set_position(pyargs('x', x_dest0, 'y', y_dest0, 'z', z_agarre, ...
        'roll', 180, 'pitch', 0, 'yaw', yaw_actual, ...
        'speed', int32(100), 'wait', true, 'radius', int32(10)));

    arm.open_lite6_gripper();
    pause(0.5);

    arm.stop_lite6_gripper();
    pause(0.5);


    %{
     * Paso 7. Retirada.
     * Eleva el brazo verticalmente después de liberar la
     * pieza, conservando la orientación alcanzada.
    %}

    arm.set_position(pyargs('x', x_dest0, 'y', y_dest0, 'z', z_segura, ...
        'roll', 180, 'pitch', 0, 'yaw', yaw_actual, ...
        'speed', int32(100), 'wait', true, 'radius', int32(5)));

    pause(0.3);


    %{
     * Paso 8. Restauración de la orientación.
     * Aplica el ángulo inverso a la sexta articulación
     * para deshacer el giro relativo y preparar el brazo
     * para la manipulación de la siguiente pieza.
    %}

    arm.set_servo_angle(pyargs('servo_id', int32(6), 'angle', -giro_j6, ...
        'relative', true, 'speed', int32(100), 'wait', true));

    pause(0.3);

end

%{
 * 5. Finalización.
 * Una vez ejecutada la secuencia de movimientos para todas
 * las piezas, desplaza el brazo a una posición de reposo
 * preestablecida y finaliza la conexión con el robot.
%}

arm.set_position(pyargs('x', 100, 'y', 0, 'z', 150, ...
    'roll', 180, 'pitch', 0, 'yaw', 0, ...
    'speed', int32(100), 'wait', true, 'radius', int32(10)));

pause(0.5);

arm.disconnect();

fprintf('¡Ensamblaje completado!\n');
