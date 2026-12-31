@echo off
rem Builds and test-signs the ARM64 UMDF 2.x NfcCx 1.0 NFC driver package:
rem   EpiNfc.dll, EpiNfc.inf, epinfc.cat -> build\driver\
rem Set EWDK to the EWDK drive if it is not H:.
rem Optionally set CERT to a SHA-1 thumbprint in CurrentUser\My; if unset,
rem looks up the test-signing certificate in CurrentUser\My dynamically.
setlocal
if not defined EWDK set "EWDK=H:"
set "KIT=%EWDK%\Program Files\Windows Kits\10"
set "VER=10.0.28000.0"
set "UMDF=2.31"

if not defined CERT (
  for /f "usebackq delims=" %%T in (`powershell -NoProfile -Command "$s=New-Object System.Security.Cryptography.X509Certificates.X509Store('My','CurrentUser');$s.Open('ReadOnly');$c=$s.Certificates|Where-Object{$_.HasPrivateKey -and $_.Subject -match 'spacewar'}|Select-Object -First 1;$s.Close();if($c){$c.Thumbprint}"`) do set "CERT=%%T"
)
if not defined CERT (
  echo Set CERT to your test-signing certificate SHA-1 thumbprint ^(CurrentUser\My^).
  exit /b 1
)

set "VC="
for /d %%D in ("%EWDK%\Program Files\Microsoft Visual Studio\18\BuildTools\VC\Tools\MSVC\*") do set "VC=%%D"
if not defined VC (
  echo MSVC not found on %EWDK%
  exit /b 1
)

set "CL=" & set "_CL_=" & set "LINK=" & set "_LINK_=" & set "INCLUDE=" & set "LIB="
set "BIN=%VC%\bin\Hostx64\arm64"
set "PATH=%VC%\bin\Hostx64\x64;%PATH%"
set "SIGNTOOL=%KIT%\bin\%VER%\x64\signtool.exe"
set "INF2CAT=%KIT%\bin\%VER%\x86\inf2cat.exe"
set "INFVERIF=%KIT%\Tools\%VER%\x64\infverif.exe"
set "SRC=%~dp0driver"
for %%D in ("%~dp0..") do set "ROOT=%%~fD"
set "OUT=%ROOT%\build\driver"
set "OBJ=%ROOT%\build\obj\driver"
set "PKG=%OBJ%\package"
if not exist "%OUT%" mkdir "%OUT%"
if not exist "%PKG%" mkdir "%PKG%"
del /q "%PKG%\*" "%OUT%\EpiNfc.dll" "%OUT%\EpiNfc.inf" "%OUT%\epinfc.cat" >nul 2>&1

set "FLAGS=/nologo /c /MP /W4 /WX /O2 /GS /guard:cf /Gy /Zi /utf-8 /std:c++17 /permissive- /external:W0 /EHsc /MT /DUNICODE /D_UNICODE /DUMDF_DRIVER=2 /D_WIN32_WINNT=0x0A00 /DWINVER=0x0A00 /DNTDDI_VERSION=0x0A00000C"
if /i "%~1"=="analyze" set "FLAGS=%FLAGS% /analyze /analyze:WX- /analyze:external-"

echo [1/4] compile and link EpiNfc.dll
"%BIN%\cl.exe" %FLAGS% /DUMDF_VERSION_MAJOR=2 /DUMDF_VERSION_MINOR=31 ^
 /external:I "%KIT%\Include\wdf\umdf\%UMDF%" ^
 /external:I "%KIT%\Include\%VER%\um\nfc\1.0" ^
 /external:I "%VC%\include" ^
 /external:I "%KIT%\Include\%VER%\ucrt" ^
 /external:I "%KIT%\Include\%VER%\shared" ^
 /external:I "%KIT%\Include\%VER%\um" ^
 /Fo"%OBJ%\\" /Fd"%OBJ%\cl.pdb" "%SRC%\driver.cxx" || exit /b 1

"%BIN%\link.exe" /NOLOGO /WX /MACHINE:ARM64 /DLL /SUBSYSTEM:WINDOWS,10.00 /INCREMENTAL:NO /OPT:REF /OPT:ICF /GUARD:CF /DYNAMICBASE /NXCOMPAT /RELEASE /DEBUG ^
 /PDB:"%OUT%\EpiNfc.pdb" /IMPLIB:"%OBJ%\EpiNfc.lib" /OUT:"%PKG%\EpiNfc.dll" ^
 /LIBPATH:"%VC%\lib\arm64" /LIBPATH:"%KIT%\Lib\%VER%\ucrt\arm64" /LIBPATH:"%KIT%\Lib\%VER%\um\arm64" ^
 "%OBJ%\driver.obj" ^
 "%KIT%\Lib\wdf\umdf\arm64\%UMDF%\WdfDriverStubUm.lib" ^
 "%KIT%\Lib\%VER%\um\arm64\nfc\1.0\nfccxstub.lib" ^
 ntdll.lib kernel32.lib || exit /b 1

echo [2/4] sign and check EpiNfc.inf
"%SIGNTOOL%" sign /fd SHA256 /s My /sha1 %CERT% "%PKG%\EpiNfc.dll" || exit /b 1
copy /y "%SRC%\EpiNfc.inf" "%PKG%\EpiNfc.inf" >nul || exit /b 1
"%INFVERIF%" /w /v "%PKG%\EpiNfc.inf" || exit /b 1

echo [3/4] catalog
"%INF2CAT%" /driver:"%PKG%" /os:10_CO_ARM64,10_NI_ARM64,10_GE_ARM64 /uselocaltime || exit /b 1
"%SIGNTOOL%" sign /fd SHA256 /s My /sha1 %CERT% "%PKG%\epinfc.cat" || exit /b 1

echo [4/4] copy
copy /y "%PKG%\*" "%OUT%\" >nul || exit /b 1
echo BUILD_OK
