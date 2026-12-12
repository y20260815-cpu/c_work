@echo off
setlocal

:: git 위치 찾기
set GIT=
if exist "C:\Program Files\Git\cmd\git.exe" set GIT=C:\Program Files\Git\cmd\git.exe
if exist "C:\Program Files\Git\bin\git.exe" set GIT=C:\Program Files\Git\bin\git.exe
if "%GIT%"=="" (
  echo [INFO] git not found, trying winget...
  winget install --id Git.Git -e --source winget --accept-package-agreements --accept-source-agreements
  set GIT=C:\Program Files\Git\cmd\git.exe
)
echo GIT=%GIT%

:: init
if not exist ".git" (
  "%GIT%" init
  echo git init done
)

:: .gitignore
if not exist ".gitignore" (
  echo .pio/> .gitignore
  echo .vscode/>> .gitignore
  echo *.o>> .gitignore
  echo *.bin>> .gitignore
  echo git_setup_log.txt>> .gitignore
)

:: 사용자 설정
"%GIT%" config user.name "ESP32 Dev"
"%GIT%" config user.email "dev@local"

:: add + commit
"%GIT%" add -A
"%GIT%" status --short
"%GIT%" commit -m "feat: drive-time display, buzzer one-shot, emb_error alarm overlay, reset clears time"

:: 결과 로그
"%GIT%" log --oneline -5
echo === DONE ===
