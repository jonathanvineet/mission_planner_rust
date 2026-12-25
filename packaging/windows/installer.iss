; Inno Setup 6 script for Mission Planner RS.
; Compiled by build-windows.ps1, which passes AppVersion, AppVersionQuad, StageDir, OutputDir, IconFile.

#ifndef AppVersion
  #define AppVersion "0.0.0"
#endif
#ifndef AppVersionQuad
  #define AppVersionQuad "0.0.0.0"
#endif
#ifndef StageDir
  #define StageDir "..\..\dist\stage"
#endif
#ifndef OutputDir
  #define OutputDir "..\..\dist"
#endif
#ifndef IconFile
  #define IconFile "..\icon\out\icon.ico"
#endif

[Setup]
; App identifier: io.github.jonathanvineet.MissionPlannerRS (publisher: Mission Planner RS contributors).
; Stable AppId GUID: never change it, upgrades rely on it.
AppId={{6E0B3C2A-5D7F-4F6B-9A8E-3C1D2B4A5F60}
AppName=Mission Planner RS
AppVersion={#AppVersion}
AppVerName=Mission Planner RS {#AppVersion}
AppPublisher=Mission Planner RS contributors
AppPublisherURL=https://github.com/jonathanvineet/mission_planner_rust
VersionInfoVersion={#AppVersionQuad}
DefaultDirName={autopf}\Mission Planner RS
DefaultGroupName=Mission Planner RS
DisableProgramGroupPage=yes
OutputDir={#OutputDir}
OutputBaseFilename=MissionPlannerRS-{#AppVersion}-windows-x86_64-setup
SetupIconFile={#IconFile}
UninstallDisplayIcon={app}\missionplanner-rs.exe
Compression=lzma2/max
SolidCompression=yes
WizardStyle=modern
; 'x64' works on every Inno Setup 6.x (x64compatible needs 6.3+, which runners may not have).
ArchitecturesAllowed=x64
ArchitecturesInstallIn64BitMode=x64
PrivilegesRequired=lowest
PrivilegesRequiredOverridesAllowed=dialog
InfoAfterFile={#StageDir}\README.txt

[Languages]
Name: "english"; MessagesFile: "compiler:Default.isl"

[Tasks]
Name: "desktopicon"; Description: "{cm:CreateDesktopIcon}"; GroupDescription: "{cm:AdditionalIcons}"; Flags: unchecked

[Files]
Source: "{#StageDir}\*"; DestDir: "{app}"; Flags: ignoreversion recursesubdirs

[Icons]
Name: "{autoprograms}\Mission Planner RS"; Filename: "{app}\missionplanner-rs.exe"
Name: "{autodesktop}\Mission Planner RS"; Filename: "{app}\missionplanner-rs.exe"; Tasks: desktopicon

[Registry]
; Let users double-click .waypoints / .plan files.
Root: HKA; Subkey: "Software\Classes\.waypoints"; ValueType: string; ValueName: ""; ValueData: "MissionPlannerRS.waypoints"; Flags: uninsdeletevalue
Root: HKA; Subkey: "Software\Classes\MissionPlannerRS.waypoints"; ValueType: string; ValueName: ""; ValueData: "Mission waypoints"; Flags: uninsdeletekey
Root: HKA; Subkey: "Software\Classes\MissionPlannerRS.waypoints\DefaultIcon"; ValueType: string; ValueName: ""; ValueData: "{app}\missionplanner-rs.exe,0"
Root: HKA; Subkey: "Software\Classes\MissionPlannerRS.waypoints\shell\open\command"; ValueType: string; ValueName: ""; ValueData: """{app}\missionplanner-rs.exe"" ""%1"""

[Run]
Filename: "{app}\missionplanner-rs.exe"; Description: "{cm:LaunchProgram,Mission Planner RS}"; Flags: nowait postinstall skipifsilent
