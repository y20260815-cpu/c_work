# git_setup.ps1  — git 설치 확인 + init + commit
$ErrorActionPreference = 'Stop'
$repoRoot = "C:\Users\admin\SynologyDrive\6k2jvr_work\prj_ESPN32\esp32_core_x3_ros_qlogic"

# 1. git 위치 찾기
$gitExe = $null
$candidates = @(
  "C:\Program Files\Git\cmd\git.exe",
  "C:\Program Files\Git\bin\git.exe",
  "C:\Program Files (x86)\Git\cmd\git.exe"
)
foreach ($c in $candidates) {
  if (Test-Path $c) { $gitExe = $c; break }
}
if (-not $gitExe) {
  # PATH에서도 한 번 더 시도
  try { $gitExe = (Get-Command git).Source } catch {}
}

if (-not $gitExe) {
  Write-Host "=== git 미설치. winget으로 자동 설치 중... ===" -ForegroundColor Yellow
  winget install --id Git.Git -e --source winget --accept-package-agreements --accept-source-agreements
  # 설치 후 재확인
  $gitExe = "C:\Program Files\Git\cmd\git.exe"
  if (-not (Test-Path $gitExe)) {
    Write-Error "git 설치 실패. 수동으로 https://git-scm.com 에서 설치 후 다시 실행하세요."
    exit 1
  }
  Write-Host "git 설치 완료: $gitExe" -ForegroundColor Green
} else {
  Write-Host "git 발견: $gitExe" -ForegroundColor Green
}

Set-Location $repoRoot

# 2. .git 폴더 없으면 init
if (-not (Test-Path ".git")) {
  & $gitExe init
  Write-Host "git init 완료" -ForegroundColor Green
} else {
  Write-Host "이미 git 저장소입니다." -ForegroundColor Cyan
}

# 3. .gitignore 없으면 생성 (PlatformIO 기본)
if (-not (Test-Path ".gitignore")) {
  @"
.pio/
.vscode/
*.d
*.o
*.map
*.elf
*.bin
"@ | Set-Content ".gitignore" -Encoding UTF8
  Write-Host ".gitignore 생성 완료" -ForegroundColor Green
}

# 4. 사용자 정보 (로컬 전용, 없으면 설정)
$userName  = & $gitExe config user.name  2>$null
$userEmail = & $gitExe config user.email 2>$null
if (-not $userName)  { & $gitExe config user.name  "ESP32 Dev" }
if (-not $userEmail) { & $gitExe config user.email "dev@local" }

# 5. 스테이징 + 커밋
& $gitExe add -A
$status = & $gitExe status --short
if (-not $status) {
  Write-Host "변경 사항 없음 — 커밋 스킵" -ForegroundColor Yellow
} else {
  Write-Host "변경 파일:`n$status" -ForegroundColor Cyan
  $msg = "feat: drive-time display, buzzer one-shot, emb_error overlay, default reset clears time [$(Get-Date -Format 'yyyy-MM-dd HH:mm')]"
  & $gitExe commit -m $msg
  Write-Host "커밋 완료!" -ForegroundColor Green
}

& $gitExe log --oneline -5
