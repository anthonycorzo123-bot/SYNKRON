#define Nombre "HMI Sincronizacion"
#define Version "1.0"
#define Exe "HMI_Sincronizacion.exe"

[Setup]
AppId={{6E2B4C1A-9F3D-4B8E-A7C2-5D1F0E9B3A44}
AppName={#Nombre}
AppVersion={#Version}
AppPublisher=Juan - Control Industrial I, U. de Pamplona
DefaultDirName={localappdata}\Programs\HMI_Sincronizacion
DefaultGroupName={#Nombre}
PrivilegesRequired=lowest
OutputDir=salida
OutputBaseFilename=Instalador_HMI_Sincronizacion
SetupIconFile=icono.ico
UninstallDisplayIcon={app}\{#Exe}
Compression=lzma2/ultra64
SolidCompression=yes
WizardStyle=modern
ArchitecturesAllowed=x64compatible
ArchitecturesInstallIn64BitMode=x64compatible

[Languages]
Name: "es"; MessagesFile: "compiler:Languages\Spanish.isl"

[Tasks]
Name: "escritorio"; Description: "Crear acceso directo en el escritorio"; GroupDescription: "Accesos directos:"

[Dirs]
Name: "{userdocs}\HMI_Sincronizacion"

[Files]
Source: "dist\HMI_Sincronizacion\*"; DestDir: "{app}"; Flags: recursesubdirs createallsubdirs ignoreversion
Source: "..\hmi\DOCUMENTACION_HMI.md"; DestDir: "{app}\doc"; Flags: ignoreversion skipifsourcedoesntexist
Source: "LEEME.txt"; DestDir: "{app}\doc"; Flags: ignoreversion isreadme

[Icons]
Name: "{group}\{#Nombre}"; Filename: "{app}\{#Exe}"
Name: "{group}\Datos guardados"; Filename: "{userdocs}\HMI_Sincronizacion"
Name: "{group}\Desinstalar {#Nombre}"; Filename: "{uninstallexe}"
Name: "{userdesktop}\{#Nombre}"; Filename: "{app}\{#Exe}"; Tasks: escritorio

[Run]
Filename: "{app}\{#Exe}"; Description: "Abrir {#Nombre}"; Flags: nowait postinstall skipifsilent
