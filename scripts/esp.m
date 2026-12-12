function out = esp(cmd, espera, hasta)
% ESP  Envia un comando a la ESP32 (sincronizacion_3motores) y devuelve lo que responde.
%   esp('?')  esp('3', 8, 'FIN_DATOS')   esp('cerrar')
%   esp('baud', 921600)  firmware de la PCB  |  esp('baud', 115200)  firmware viejo (por defecto)
%   esp('baud')          dice la velocidad actual
global ESP_PUERTO ESP_BAUD ESP_COM
if isempty(ESP_BAUD), ESP_BAUD = 115200; end
if isempty(ESP_COM), ESP_COM = 'COM3'; end
if strcmp(cmd, 'com')
    if nargin >= 2, ESP_COM = espera; ESP_PUERTO = []; end
    out = sprintf('ESP en %s', ESP_COM); return
end
if strcmp(cmd, 'baud')
    if nargin >= 2, ESP_BAUD = espera; ESP_PUERTO = []; end   % cierra el puerto: se reabre a la nueva velocidad
    out = sprintf('ESP a %d baudios', ESP_BAUD); return
end
if nargin < 2, espera = 1.5; end
if nargin < 3, hasta = ''; end
if strcmp(cmd, 'cerrar'), ESP_PUERTO = []; out = ''; return; end
if isempty(ESP_PUERTO) || ~isvalid(ESP_PUERTO)
    ESP_PUERTO = serialport(ESP_COM, ESP_BAUD, 'Timeout', 0.2);
    setDTR(ESP_PUERTO, false); setRTS(ESP_PUERTO, false);
    pause(0.5);
end
s = ESP_PUERTO;
try, s.NumBytesAvailable; catch, delete(s); ESP_PUERTO = serialport(ESP_COM, ESP_BAUD, 'Timeout', 0.2); setDTR(ESP_PUERTO, false); setRTS(ESP_PUERTO, false); pause(0.5); s = ESP_PUERTO; end
if ~isempty(cmd) && s.NumBytesAvailable > 0, read(s, s.NumBytesAvailable, 'char'); end   % con cmd vacio NO se descarta lo pendiente
if ~isempty(cmd), writeline(s, cmd); end
out = ''; t0 = tic; tult = tic;
while toc(t0) < espera || (~isempty(hasta) && ~contains(out, hasta) && toc(tult) < 3 && toc(t0) < espera + 30)
    n = s.NumBytesAvailable;
    if n > 0, out = [out read(s, n, 'char')]; tult = tic; else, pause(0.05); end
    if ~isempty(hasta) && contains(out, hasta) && toc(t0) > 0.3, pause(0.2); n = s.NumBytesAvailable; if n > 0, out = [out read(s, n, 'char')]; end; break; end
end
end
