@echo off
setlocal

if not exist "%~dp0sim\build.gradle" (
    git -C "%~dp0." submodule update --init sim
    if errorlevel 1 exit /b 1
)

if not defined JAVA_HOME if exist "%ProgramFiles%\Android\Android Studio\jbr\bin\java.exe" (
    set "JAVA_HOME=%ProgramFiles%\Android\Android Studio\jbr"
)
if not defined ANDROID_HOME if not defined ANDROID_SDK_ROOT if exist "%LOCALAPPDATA%\Android\Sdk\platforms" (
    set "ANDROID_HOME=%LOCALAPPDATA%\Android\Sdk"
)

call "%~dp0gradlew.bat" -p "%~dp0sim" -I "%~dp0sim-robot\team-sim.gradle" run %*
exit /b %ERRORLEVEL%
