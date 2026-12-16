; The Windows setup, made with Inno Setup 6:  iscc packaging\setup.iss   It needs the folder ned2-simulator, which the
; workflow release.yml puts together. It installs for the current user only, so no administrator is needed. It looks whether
; Webots R2027a is on this computer and offers to download it only if not. An older Webots for all users stays as it is.
; One for this user only can't: Webots' setup asks, removes it and installs R2027a in its place.
#define Webots "R2027a"
#define WebotsSum "439aa7d95462597835356a1204dfed34885a9adfdce478f52fd24a507c59c72f"
#define Version GetEnv("NED2_VERSION")
#define Home "https://github.com/Geisler-at-Savonia/ned2-webots-simulator"

[Setup]
AppId={{5B0C6B64-6C58-4E0B-9C0B-7E0D3B6E2D12}
AppName=Ned2 simulator
AppVersion={#Version}
AppPublisher=ned2-webots-simulator
AppPublisherURL={#Home}
AppSupportURL={#Home}/issues
DefaultDirName={autopf}\Ned2 simulator
PrivilegesRequired=lowest
DisableProgramGroupPage=yes
DisableDirPage=auto
ArchitecturesAllowed=x64compatible
ArchitecturesInstallIn64BitMode=x64compatible
MinVersion=10.0
WizardStyle=modern
SetupIconFile=icon.ico
UninstallDisplayIcon={app}\icon.ico
Compression=lzma2
SolidCompression=yes
OutputDir=..
OutputBaseFilename=ned2-simulator-windows-setup

[Tasks]
Name: webots; Description: "{code:WebotsText}"; GroupDescription: "Not found on this computer, and needed:"; Check: WebotsMissing
Name: desktopicon; Description: "An icon on the desktop"; GroupDescription: "Also:"

[InstallDelete]
Type: filesandordirs; Name: "{app}\python"
Type: filesandordirs; Name: "{app}\controllers"
Type: filesandordirs; Name: "{app}\plugins"
Type: filesandordirs; Name: "{app}\protos"

[Files]
Source: "..\ned2-simulator\*"; DestDir: "{app}"; Flags: recursesubdirs createallsubdirs ignoreversion
Source: "icon.ico"; DestDir: "{app}"; Flags: ignoreversion

[Icons]
Name: "{autoprograms}\Ned2 simulator"; Filename: "{app}\Start simulator.bat"; WorkingDir: "{app}"; IconFilename: "{app}\icon.ico"
Name: "{autoprograms}\Python for Ned2 programs"; Filename: "{app}\tools\Python for my programs.bat"; WorkingDir: "{app}"
Name: "{autodesktop}\Ned2 simulator"; Filename: "{app}\Start simulator.bat"; WorkingDir: "{app}"; IconFilename: "{app}\icon.ico"; Tasks: desktopicon

[Run]
Filename: "{tmp}\webots_setup.exe"; Parameters: "/SILENT /SUPPRESSMSGBOXES /NORESTART /CURRENTUSER"; StatusMsg: "Installing Webots {#Webots}. This takes a few minutes ..."; Tasks: webots; AfterInstall: LookAgain
Filename: "{app}\Start simulator.bat"; Description: "Start the simulator now"; Flags: postinstall shellexec nowait skipifsilent

[UninstallDelete]
Type: filesandordirs; Name: "{app}\python"
Type: files; Name: "{app}\worlds\.*.wbproj"

[Code]
var
  DownloadPage: TDownloadWizardPage;

function IsWebots(Folder: String): Boolean;
var
  Version: AnsiString;
begin
  Result := (Folder <> '') and LoadStringFromFile(AddBackslash(Folder) + 'resources\version.txt', Version)
    and (Pos('{#Webots}', String(Version)) = 1);
end;

function FromRegistry(Root: Integer): String;         { Webots' own setup notes its folder here }
begin
  if not RegQueryStringValue(Root, 'Software\Microsoft\Windows\CurrentVersion\Uninstall\Webots_is1', 'InstallLocation', Result) then
    Result := '';
end;

function WebotsMissing: Boolean;                      { the same places as in "Start simulator.bat" }
begin
  Result := not (IsWebots(FromRegistry(HKCU)) or IsWebots(FromRegistry(HKLM64)) or IsWebots(GetEnv('WEBOTS_HOME'))
    or IsWebots(ExpandConstant('{localappdata}\Programs\Webots')) or IsWebots(ExpandConstant('{commonpf64}\Webots')));
  if Result then Log('Webots {#Webots}: not found') else Log('Webots {#Webots}: already on this computer');
end;

function WebotsText(Param: String): String;
begin
  Result := 'Webots {#Webots}: the physics simulator that does the calculations (278 MB to download)';
  if FromRegistry(HKCU) <> '' then Result := Result + '. It replaces the older Webots of this user; Webots'' setup asks before it does.';
end;

procedure LookAgain;
begin
  if WebotsMissing then
    SuppressibleMsgBox('Webots {#Webots} was not installed, and the simulator cannot run without it.' + #13#10
      + 'Run this setup again, or install Webots from github.com/cyberbotics/webots/releases.', mbError, MB_OK, IDOK);
end;

procedure InitializeWizard;
begin
  DownloadPage := CreateDownloadPage('Downloading Webots', 'Webots {#Webots} comes from its makers'' page on GitHub.', nil);
end;

function PrepareToInstall(var NeedsRestart: Boolean): String;
begin
  Result := '';
  if not WizardIsTaskSelected('webots') then exit;
  DownloadPage.Clear;
  DownloadPage.Add('https://github.com/cyberbotics/webots/releases/download/{#Webots}/webots-{#Webots}_setup.exe', 'webots_setup.exe', '{#WebotsSum}');
  DownloadPage.Show;
  try
    try
      DownloadPage.Download;
    except
      if DownloadPage.AbortedByUser then Result := 'The download of Webots was stopped.'
      else Result := 'Webots could not be downloaded: ' + GetExceptionMessage;
    end;
  finally
    DownloadPage.Hide;
  end;
end;
