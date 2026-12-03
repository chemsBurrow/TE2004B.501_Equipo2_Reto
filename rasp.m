%{
 * Archivo: rasp.m
 * Descripción: Adquiere imágenes mediante una Raspberry Pi 5,
 * identifica las piezas del rompecabezas y calcula sus coordenadas
 * de origen, destino y ángulos de rotación. Envía los datos al
 * subsistema de control robótico mediante ThingSpeak.
 *
 * Autores: [Santiago Alejandro Muradás Ramírez, A01739610]
 *          [Adolfo Rodríguez Rodríguez, A01739189]
 *          [Juliana López Carbonell, A01739515]
 * Fecha: [01/12/2026]
%}

function vision_rpi()
    %% 1. Configuración de ThingSpeak y Raspberry Pi 5
    % Establece la conexión con la Raspberry Pi, la cámara
    % y el canal de comunicación de ThingSpeak.

    channelID   = 3603656;
    writeAPIKey = 'LCKHRCVTRU1YHRBS';

    % Conexión a la Raspberry Pi 5
    r = raspi('192.168.137.157', 'roro', 'roro');

    % Conectar a la Logitech C270 USB en máxima resolución HD (1280x720)
    w = webcam(r, 1, '1280x960');

    colores_secuencia = {'verde', 'naranja', 'azul', 'rosa', 'amarillo'};
    % Esta variable se utilizó para pruebas de relación brazo/nube de puntos.
    % Cuando es true, el brazo se dirige a las coordenadas del punto más cercano al objetivo.
    % De lo contrario, calcula la posición real usando la nube
    usar_snap_a_nube  = false;

    %% 2. Captura de imágenes
    % Adquiere la imagen del tablero y prepara la imagen
    % de referencia del rompecabezas resuelto.

    % Descartar frames iniciales para estabilizar exposición automática
    for k = 1:5
        i = snapshot(w);
    end
    clear w;

    imag = imcrop(i, [0 27 1280 720]);
    solved = imread('solved_dino.jpg');
    if size(solved, 2) ~= 1280
        solved = imresize(solved, [720 1280]);
    end
    solved = imcrop(solved, [0 27 1280 720]);

    %% 3. Calibración del tablero
    % Detecta las esquinas, corrige las variaciones de iluminación
    % y establece la transformación de píxeles a milímetros.

    [cornershor, cornersver] = encontrar_esquinas(imag); % funcion local para localizar esquinas
    if any(isnan(cornershor))
        clear r;
        error('No se detectaron las 4 esquinas del tablero. Revisa iluminación/umbrales.');
    end

    imag = calibrar_blanco_marco(imag, cornershor, cornersver); % funcion local para reduccion de errores por iluminacion

    % repetir para imagen del modelo resuelto
    [cornershor_sol, cornersver_sol] = encontrar_esquinas(solved);
    if ~any(isnan(cornershor_sol))
        solved = calibrar_blanco_marco(solved, cornershor_sol, cornersver_sol);
    end

    N = 10; % Tablero de 10x10 cuadros, ampliable para mejorar la presicion
    puntos_plano = [0, 0; 
                    N, 0; 
                    N, N; 
                    0, N];
    puntos_img   = [cornershor(:), cornersver(:)];

    %Las siguientes funciones de matlab calculan la ubicación de los puntos de la nube de acuerdo a las 4 esquinas de referencia
    tform_plano2img = fitgeotrans(puntos_plano, puntos_img, 'projective');
    [gx, gy] = meshgrid(0:N, 0:N); 
    nube_puntos = transformPointsForward(tform_plano2img, [gx(:), gy(:)]); 

    %Se traducen los puntos de la nube a las coordenadas del robot con las mismas funciones
    puntos_robot = [ 406, -147;   % Esquina 1
                     110, -147;   % Esquina 2
                     105,  145;   % Esquina 3
                     406,  145];  % Esquina 4

    tform_cam2robot = fitgeotrans(puntos_img, puntos_robot, 'projective');
    nube_robot_mm   = transformPointsForward(tform_cam2robot, nube_puntos);

    mask_tablero = poly2mask(cornershor, cornersver, size(imag, 1), size(imag, 2));
    if ~any(isnan(cornershor_sol))
        mask_tablero_sol = poly2mask(cornershor_sol, cornersver_sol, size(solved, 1), size(solved, 2));
    else
        mask_tablero_sol = mask_tablero;
    end

    %% 4. Detección de piezas y cálculo de coordenadas
    % Identifica las piezas por color y determina sus posiciones
    % iniciales, finales y ángulos de rotación.

    xs_orig = []; ys_orig = [];
    xs_dest = []; ys_dest = [];
    giros   = [];

    figure; imshow(imag); hold on;
    viscircles(puntos_img, 8, 'Color', 'g');
    plot(nube_puntos(:,1), nube_puntos(:,2), 'r+', 'MarkerSize', 6, 'LineWidth', 1);

    for c = 1:numel(colores_secuencia)
        color_objetivo = colores_secuencia{c};
        piezas_act = detectar_piezas_color(imag, color_objetivo, mask_tablero); %funcion local de deteccion de piezas y agarres
        piezas_sol = detectar_piezas_color(solved, color_objetivo, mask_tablero_sol); %repetir para modelo resuelto

        if isempty(piezas_act)
            warning('No se encontró ninguna pieza de color: %s', color_objetivo);
            continue;
        end

        if numel(piezas_act) ~= numel(piezas_sol)
            warning('Cantidad distinta en %s: %d detectadas vs %d en solved.', ...
                color_objetivo, numel(piezas_act), numel(piezas_sol));
        end

        num_piezas = min(numel(piezas_act), numel(piezas_sol));

        % determinacion de coordenadas de las piezas
        for k = 1:num_piezas
            muesca_px  = piezas_act(k).muesca_px;
            muesca_px0 = piezas_sol(k).muesca_px;

            plot(muesca_px(1), muesca_px(2), 'c*', 'MarkerSize', 12, 'LineWidth', 2);
            text(muesca_px(1) + 10, muesca_px(2), sprintf('%s #%d', color_objetivo, k), ...
                'Color', 'yellow', 'FontWeight', 'bold', 'FontSize', 10);

            if usar_snap_a_nube
                distancias = hypot(nube_puntos(:,1) - muesca_px(1), nube_puntos(:,2) - muesca_px(2));
                [~, nodo_idx] = min(distancias);
                x_dest = nube_robot_mm(nodo_idx, 1);
                y_dest = nube_robot_mm(nodo_idx, 2);
            else
                muesca_mm = transformPointsForward(tform_cam2robot, muesca_px); %funcion matlab que hace el calculo de coordenadas respecto a la nube automaticamente
                x_dest = muesca_mm(1);
                y_dest = muesca_mm(2);
            end

            %calculo de coordenadas en el modelo resuelto
            muesca_mm0 = transformPointsForward(tform_cam2robot, muesca_px0);
            x_dest0 = muesca_mm0(1);
            y_dest0 = muesca_mm0(2);

            delta_ang = calcular_rotacion_silueta(piezas_act(k).mask, piezas_sol(k).mask, tform_cam2robot); %funcion local para calculo de rotacion

            xs_orig(end+1) = x_dest;    %#ok<AGROW>
            ys_orig(end+1) = y_dest;    %#ok<AGROW>
            xs_dest(end+1) = x_dest0;   %#ok<AGROW>
            ys_dest(end+1) = y_dest0;   %#ok<AGROW>
            giros(end+1)   = delta_ang; %#ok<AGROW>

            fprintf('[%s #%d] Orig:(%.2f, %.2f) -> Dest:(%.2f, %.2f) | J6: %.1f deg\n', ...
                color_objetivo, k, x_dest, y_dest, x_dest0, y_dest0, delta_ang);
        end
    end
    title(sprintf('Total piezas detectadas: %d', numel(xs_orig)));
    hold off;

    if isempty(xs_orig)
        clear r;
        error('No se detectó ninguna pieza para enviar.');
    end

    %% 5. Envío de datos a ThingSpeak
    % Agrupa las coordenadas y los ángulos en un lote
    % de datos y los publica en el canal de ThingSpeak.

    job_id = num2str(round(posixtime(datetime('now'))));

    str_x_orig = strjoin(compose('%.2f', xs_orig), ',');
    str_y_orig = strjoin(compose('%.2f', ys_orig), ',');
    str_x_dest = strjoin(compose('%.2f', xs_dest), ',');
    str_y_dest = strjoin(compose('%.2f', ys_dest), ',');
    str_giros  = strjoin(compose('%.1f', giros),   ',');

    respuesta = webwrite('https://api.thingspeak.com/update', ...
        'api_key', writeAPIKey, ...
        'field1', job_id, ...
        'field2', str_x_orig, ...
        'field3', str_y_orig, ...
        'field4', str_x_dest, ...
        'field5', str_y_dest, ...
        'field6', str_giros);

    fprintf('\nLote enviado a ThingSpeak | Job ID: %s | Entry ID: %s\n', job_id, string(respuesta));
    clear r;
end


%% Funciones locales

%{
 * Corrige las variaciones de iluminación de la imagen
 * utilizando el marco blanco del tablero como referencia.
 * Ajusta individualmente los canales RGB.
%}
function img_calibrada = calibrar_blanco_marco(img, cornershor, cornersver)
    [H, W, ~] = size(img);
    mask_int = poly2mask(cornershor, cornersver, H, W);
    mask_marco = imdilate(mask_int, strel('disk', 19)) & ~imdilate(mask_int, strel('disk', 4));

    img_d = im2double(img);
    R = img_d(:,:,1); G = img_d(:,:,2); B = img_d(:,:,3);
    brillo = (R + G + B) / 3;

    pix_validos = mask_marco & (brillo > prctile(brillo(mask_marco), 45));
    [y_pts, x_pts] = find(pix_validos);

    if numel(x_pts) < 50
        img_calibrada = img;
        return;
    end

    A = [x_pts, y_pts, ones(size(x_pts))];
    [X_grid, Y_grid] = meshgrid(1:W, 1:H);

    coef_R = A \ R(pix_validos);
    coef_G = A \ G(pix_validos);
    coef_B = A \ B(pix_validos);

    plano_R = max(coef_R(1)*X_grid + coef_R(2)*Y_grid + coef_R(3), 0.15);
    plano_G = max(coef_G(1)*X_grid + coef_G(2)*Y_grid + coef_G(3), 0.15);
    plano_B = max(coef_B(1)*X_grid + coef_B(2)*Y_grid + coef_B(3), 0.15);

    target = 0.92;
    R_corr = R .* (target ./ plano_R);
    G_corr = G .* (target ./ plano_G);
    B_corr = B .* (target ./ plano_B);

    img_calibrada = im2uint8(min(cat(3, R_corr, G_corr, B_corr), 1.0));
end


%{
 * Identifica las cuatro esquinas del tablero mediante
 * segmentación HSV y el cálculo de la envolvente convexa.
%}
function [cornershor, cornersver] = encontrar_esquinas(imag)
    frame = rgb2hsv(imag);
    H = frame(:,:,1); S = frame(:,:,2); V = frame(:,:,3);

    %umbrales de los colores del tablero
    Umbralr = (H >= 0.00 & H <= 0.09) & (S >= 0.39 & S <= 0.54) & (V >= 0.52 & V <= 1.00);
    Umbralb = (H >= 0.52 & H <= 0.63) & (S >= 0.45 & S <= 1.00) & (V >= 0.43 & V <= 1.00);

    mask = Umbralr | Umbralb;
    mask_limpia = bwareaopen(mask, 20);

    [rows, cols] = find(mask_limpia);
    if isempty(rows)
        cornershor = nan(1, 4); cornersver = nan(1, 4);
        return;
    end

    k = convhull(cols, rows); %funcion matlab que genera el poligono minimo que cubre todos los pixeles de los umbrales (envolvente convexa)
    hull_x = cols(k); hull_y = rows(k);

    [~, idx1] = min(hull_x + hull_y); % Arriba-Izq
    [~, idx2] = max(hull_x - hull_y); % Arriba-Der
    [~, idx3] = max(hull_x + hull_y); % Abajo-Der
    [~, idx4] = min(hull_x - hull_y); % Abajo-Izq

    cornershor = [hull_x(idx1), hull_x(idx2), hull_x(idx3), hull_x(idx4)];
    cornersver = [hull_y(idx1), hull_y(idx2), hull_y(idx3), hull_y(idx4)];
end


%{
 * Identifica las piezas mediante umbrales HSV y operaciones
 * morfológicas. Obtiene su área, máscara binaria y punto
 * de agarre. Ordena las piezas del mismo color por área.
%}
function piezas = detectar_piezas_color(img, color_nombre, mask_tablero)
    hsv = rgb2hsv(img);
    img_h = hsv(:,:,1); img_s = hsv(:,:,2); img_v = hsv(:,:,3);
    usar_morfologia = true;

    switch lower(color_nombre)
        case 'verde'
            h_min = 0.219; h_max = 0.297;
            s_min = 0.222; s_max = 0.766;
            v_min = 0.382; v_max = 0.755;
        case 'naranja'
            h_min = 0.004; h_max = 0.097;
            s_min = 0.873; s_max = 1.000;
            v_min = 0.790; v_max = 1.000;
        case 'azul'
            h_min = 0.559; h_max = 0.615;
            s_min = 0.261; s_max = 0.678;
            v_min = 0.786; v_max = 1.000;
        case 'rosa'
            h_min = 0.471; h_max = 0.551;
            s_min = 0.261; s_max = 0.477;
            v_min = 0.585; v_max = 1.000;
        case 'amarillo'
            h_min = 0.098; h_max = 0.200;
            s_min = 0.168; s_max = 0.759;
            v_min = 0.824; v_max = 1.000;
            usar_morfologia = false;
        otherwise
            error('Color no válido.');
    end

    if h_min <= h_max
        cond_h = (img_h >= h_min & img_h <= h_max);
    else
        cond_h = (img_h >= h_min | img_h <= h_max);
    end

    umbral = cond_h & ...
             (img_s >= s_min & img_s <= s_max) & ...
             (img_v >= v_min & img_v <= v_max) & mask_tablero;

    %se eliminan pixeles sobrantes dentro del umbral
    if usar_morfologia
        umbral = imerode(umbral, strel('disk', 3));
        umbral = imdilate(umbral, strel('disk', 7));
        umbral = imerode(umbral, strel('disk', 5));
    end

    umbral = imclearborder(umbral);
    [~, L] = bwboundaries(umbral, 'noholes');
    prop = regionprops(L, 'BoundingBox', 'Centroid', 'Area'); %funcion matlab que devuelve caracteristicas de la(s) figura(s) dentro del umbral

    piezas = struct('muesca_px', {}, 'mask', {}, 'area', {});

    for n = 1:size(prop, 1)
        if prop(n).Area < 70
            continue;
        end

        %genera un rectangulo que envuelve la figura
        rect = prop(n).BoundingBox;
        x1 = max(1, floor(rect(1)));
        y1 = max(1, floor(rect(2)));
        x2 = min(size(img, 2), ceil(rect(1) + rect(3)));
        y2 = min(size(img, 1), ceil(rect(2) + rect(4)));

        %se busca el agarre(blanco) dentro del rectangulo de la figura
        sub_s = img_s(y1:y2, x1:x2);
        sub_v = img_v(y1:y2, x1:x2);

        blanco = (sub_s <= 0.25) & (sub_v >= 0.68);
        blanco = bwareaopen(blanco, 10);
        prop_b = regionprops(blanco, 'Area', 'Centroid');

        %se calcula posicion del agarre con el centroide de la figura extraido de regionprops
        if ~isempty(prop_b)
            [~, idx] = max([prop_b.Area]);
            cx = x1 + prop_b(idx).Centroid(1) - 1;
            cy = y1 + prop_b(idx).Centroid(2) - 1 + 10; %pequeño offset de 10 pixeles para eliminar error de coordenadas por perspectiva
        else
            cx = prop(n).Centroid(1);
            cy = prop(n).Centroid(2);
        end

        piezas(end+1).muesca_px = [cx, cy]; %#ok<AGROW>
        piezas(end).mask = (L == n);
        piezas(end).area = prop(n).Area;
    end

    if ~isempty(piezas)
        [~, orden] = sort([piezas.area], 'descend');
        piezas = piezas(orden);
    end
end


%{
 * Calcula el ángulo de rotación comparando siluetas mediante
 * IoU (Intersection over Union) en incrementos de 2 grados.
%}
function mejor_angulo = calcular_rotacion_silueta(mask_actual, mask_solved, tform_cam2robot)
    ref_mm = imref2d([320, 320], [90, 410], [-160, 160]);
    act_mm = imwarp(mask_actual, tform_cam2robot, 'OutputView', ref_mm);
    sol_mm = imwarp(mask_solved, tform_cam2robot, 'OutputView', ref_mm);

    act_mm = imfill(act_mm, 'holes');
    sol_mm = imfill(sol_mm, 'holes');

    L = 80;
    patch_act = extraer_parche_centrado(act_mm, L); %funcion local
    patch_sol = extraer_parche_centrado(sol_mm, L);

    if isempty(patch_act) || isempty(patch_sol)
        mejor_angulo = 0;
        return;
    end

    angulos = 0:2:358;
    mejor_score = -1;
    mejor_angulo = 0;

    for a = angulos
        rot = imrotate(patch_act, a, 'nearest', 'crop');
        interseccion = sum(rot & patch_sol, 'all');
        union_area   = sum(rot | patch_sol, 'all');
        score = interseccion / max(union_area, 1);

        if score > mejor_score
            mejor_score = score;
            mejor_angulo = a;
        end
    end

    mejor_angulo = mod(mejor_angulo + 180, 360) - 180;
end


%{
 * Extrae una región centrada en el centroide del objeto
 * de mayor área para facilitar la comparación de siluetas.
%}
function parche = extraer_parche_centrado(mask_bin, radio)
    props = regionprops(mask_bin, 'Centroid', 'Area');
    if isempty(props)
        parche = [];
        return;
    end
    [~, idx] = max([props.Area]);
    c = round(props(idx).Centroid);

    pad = radio + 10;
    mask_pad = padarray(mask_bin, [pad, pad], false, 'both');
    cx = c(1) + pad;
    cy = c(2) + pad;

    parche = mask_pad(cy - radio : cy + radio, cx - radio : cx + radio);
end
