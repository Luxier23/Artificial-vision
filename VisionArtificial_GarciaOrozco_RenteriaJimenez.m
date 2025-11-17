clear all
close all hidden
clc
%% Conexión a arduino.

s1inicial = 0.5
s2inicial = 0.5
a = arduino('COM7','Uno','Libraries','Servo');
%a = arduino
s1 = servo(a,'D3');
s2 = servo(a,'D5');
writePosition(s1,s1inicial);

writePosition(s2,s2inicial);

%% Asignación de cámaras.
%camaraLap = webcam ('HP Wide Vision FHD Camera');
camaraLap = webcam ('Microsoft® LifeCam HD-5000');

%% Parámetros iniciales.
% X = imread('D:\Jimena Universidad\Sexto semestre\Procesamiento digital de señales\colores.jpg');
X = snapshot (camaraLap);
X = im2double(X);
[m, n, o] = size (X); %M y N es el largo y alto de la imagen y o es la profundidad aunque ahoritra estemos trabajando con imagenes en esacala de grises.
imshow(X)
roi = roipoly;
R = X(:,:,1).*roi; 
G = X(:,:,2).*roi; 
B = X(:,:,3).*roi; 

ref(:,:,1) = sum (R(:))/sum(roi(:));
ref(:,:,2) = sum (G(:))/sum(roi(:));
ref(:,:,3) = sum (B(:))/sum(roi(:));


tic

outX_deg = s1inicial*180;
outY_deg = s2inicial*180;
previousTimeX = toc;
previousTimeY = toc;
sumaErrorX = 0;
sumaErrorY = 0;
lastErrorX = 0;
lastErrorY = 0;
outX_final = s1inicial;
outY_final = s2inicial;

kp = 0.7;
ki = 0.16;
kd = 0.09;   

while true
    X = snapshot(camaraLap);
    X = im2double(X);
    [m, n, o] = size (X); % M y N es el largo y alto de la imagen y o es la profundidad aunque ahoritra estemos trabajando con imagenes en esacala de grises.
    X = X + 0.2 * randn(m, n, o); % Para contaminar la imagen.
    
    %% Análisis de fourier.
    Xf = fftshift(fft2(X)); 

    %% Creación del filtro en frecuencia.
    H = zeros(m,n,o);
    % r = 10;
    sigma = 0.02; % radio
    for k = 1:o
        for i=1:m
            dx = (i-m/2)/(m/2);
            for j=1:n
                dy = (j-n/2)/(n/2);
                dxy = sqrt(dx^2 + dy^2);
                if dxy < sigma
                    H(i,j,k) = 0.5*cos(pi*dxy/sigma)+1;
                end
            end
        end
    end
    
    %% Aplicación del filtro en frecuencia.
    Yf = Xf .* H;

    %% Transformada inversa de fourier.
    Y = abs (ifft2(ifftshift(Yf)));

    %% Conversión HSV.
    [H, S, V] = rgb2hsv (Y); % Matrices
    umbral = 50/255;
    [h, s, v] = rgb2hsv (ref); % Valores de la referencia

    %% Búsqueda de color.
    busqH = (H > (h - umbral)) & (H < (h + umbral));
    busqS = (S > (s - umbral)) & (S < (s + umbral));
    busqV = (V > (v - umbral)) & (V < (v + umbral)); 
    busqueda = busqH .* busqS .* busqV;

    %% Calculo del centroide.
    [ceny, cenx] = find (busqueda == 1);
    x = sum (cenx) / sum (busqueda(:));
    y = sum (ceny) / sum (busqueda(:));

    %% Graficación de los resultados.
    %figure;
    %subplot(121);
    %imshow (X);
    %subplot(122);
    %imshow(busqueda);
    %hold on;
    %plot (y, x, 'or');
    
    subplot(121)
    imshow(Y);
    hold on;
    plot(x,y,'or', LineWidth=5 ); hold off;
    title ('Filtrado:');

    subplot(122)
    imshow(X);
    hold on;
    plot(x,y,'or', LineWidth=5 ); hold off;
    title ('Imagen con ruido:');

    %% Controlador PID.
    % PID constants
    if(isnan(x)==0 && isnan(y)==0)
        pause(0.2)
        errorX = (round(n/2)-x)*50/640; % determine error
        errorY = (round(m/2)-y)*37.5/480; % determine error
        
            currentTimeX = toc; % get current time
            elapsedTimeX = (currentTimeX - previousTimeX); % compute time elapsed from previous computation
        if (abs(errorX) > 2)
            % Horizontal (X)
            sumaErrorX = sumaErrorX + (errorX * elapsedTimeX); % compute integral
            rateErrorX = (errorX - lastErrorX)/elapsedTimeX; % compute derivative
            
            outX = kp*errorX + ki*sumaErrorX + kd*rateErrorX; % PID output

            % Pixeles a grados.
            %outX_deg = outX_deg + (outX * 50)/640;
            outX_deg = outX_deg + outX;

            % Grados a arduino (de 0 a 1).
            outX_final = (outX_deg / 180)

            %Bordes
            if(outX_final < 0)
                outX_final = 0;
                outX_deg   = 0;
                sumaErrorX = sumaErrorX - errorX*elapsedTimeY;
            end
    
            if(outX_final > 1)
                outX_final = 1;
                outX_deg   = 180;
                sumaErrorX = sumaErrorX - errorX*elapsedTimeY;
            end
            
            %Enviar nueva posicion a servo
            writePosition (s1,outX_final);
        end
        lastErrorX = errorX; % remember current error
        previousTimeX = currentTimeX; % remember current time
        
        currentTimeY = toc; % get current time
        elapsedTimeY = (currentTimeY - previousTimeY); % compute time elapsed from previous computation
        if (abs(errorY) > 2)
            % Vertical (Y)
            sumaErrorY = sumaErrorY + (errorY * elapsedTimeY); % compute integral
            rateErrorY = (errorY - lastErrorY)/elapsedTimeY; % compute derivative
            
            outY = kp*errorY + ki*sumaErrorY + kd*rateErrorY; % PID output

             % Pixeles a grados.
            %outY_deg = outY_deg + (outY * 37.5)/480;
            outY_deg = outY_deg + outY;

            % Grados a arduino (de 0 a 1).
            outY_final = (outY_deg / 180)

            %Bordes
            if(outY_final < 0)
                outY_final = 0;
                outY_deg = 0;
                sumaErrorY = sumaErrorY - errorY*elapsedTimeY;
            end
    
            if(outY_final > 1)
                outY_final = 1;
                outY_deg = 180;
                sumaErrorY = sumaErrorY - errorY*elapsedTimeY;
            end

            %Enviar nueva posicion al servo
            writePosition (s2,outY_final);
        end
        lastErrorY = errorY; % remember current error
        previousTimeY = currentTimeY; % remember current time

    %% Conversiones.
        % % Pixeles a grados.
        % outX_deg = outX_deg + (outX * 50)/640;
        % outY_deg = outY_deg + (outY * 37.5)/480;
        % 
        % % Grados a arduino (de 0 a 1).
        % outX_final = (outX_deg / 180);
        % outY_final = (outY_deg / 180);
        % 
        % % Validación de posiciones.
        % 
        % if(outX_final < 0)
        %     outX_final = 0;
        % end
        % 
        % if(outX_final > 1)
        %     outX_final = 1;
        % end
        % 
        % if(outY_final < 0)
        %     outY_final = 0;
        % end
        % 
        % if(outY_final > 1)
        %     outY_final = 1;
        % end
        % 
        % writePosition (s1,outX_final);
        % writePosition (s2,outY_final);
    end

end







