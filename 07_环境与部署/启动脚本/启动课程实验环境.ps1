<#
  智慧餐厅系统 —— 实验环境一键启动（Windows 主机侧）
  地区/端口约定：ROS_DOMAIN_ID=45、Unity<->ROS2 12100、Dashboard 18190
  用法：
    启动课程实验环境.cmd                 仅启动 Docker + 五个课程容器（默认）
    启动课程实验环境.cmd -Services       额外启动 18140 数据服务 / 18150 运营后台 / 18132 面板模拟器
    启动课程实验环境.cmd -Unity          额外启动 Unity 工程
    启动课程实验环境.cmd -VM             额外启动 VirtualBox 中的 Ubuntu24.04 并等待 SSH 2222
    可任意组合，如 .cmd -Services -Unity
#>
[CmdletBinding()]
param(
  [switch]$Services,
  [switch]$Unity,
  [switch]$VM
)

$ErrorActionPreference = 'Continue'
$ProgressPreference    = 'SilentlyContinue'

$Root       = 'C:\Users\hp\WorkBuddy\spaces\2026_12_03_13-56-11\edam\HBUT-RESTAURANT'
$ComposeDir = Join-Path $Root 'TeachingKit\student\ros2'
$Project    = 'hbut-student-delivery'
$UnityExe   = 'D:\classDesign\Unity\6000.3.28f1\Editor\Unity.exe'
$VBoxExe    = 'E:\VirtualBox\VirtualBoxVM.exe'
$VMName     = 'Ubuntu24.04'
$LogDir     = Join-Path $PSScriptRoot 'logs'
New-Item -ItemType Directory -Force -Path $LogDir | Out-Null

function Test-DockerEngine {
  & docker ps *> $null
  return ($LASTEXITCODE -eq 0)
}

# ---------- 1. Docker 引擎 ----------
if (-not (Test-DockerEngine)) {
  Write-Host '[1/5] 启动 Docker Desktop ...' -ForegroundColor Cyan
  $dd = 'C:\Program Files\Docker\Docker\Docker Desktop.exe'
  if (-not (Test-Path $dd)) { Write-Host "  x 未找到 Docker Desktop: $dd" -ForegroundColor Red; exit 1 }
  Start-Process $dd
  $ok = $false
  for ($i = 0; $i -lt 60; $i++) {
    Start-Sleep -Seconds 5
    if (Test-DockerEngine) { $ok = $true; Write-Host "  引擎就绪（约 $(($i+1)*5) 秒）" ; break }
  }
  if (-not $ok) { Write-Host '  x Docker 引擎 300 秒内未就绪，请手动打开 Docker Desktop 检查' -ForegroundColor Red; exit 1 }
} else {
  Write-Host '[1/5] Docker 引擎已运行' -ForegroundColor Cyan
}

# ---------- 2. 课程五容器 ----------
Write-Host '[2/5] 启动课程容器（compose 项目 ' $Project '）...' -ForegroundColor Cyan
Push-Location $ComposeDir
& docker compose --project-name $Project up -d 2>&1 | Tee-Object -FilePath (Join-Path $LogDir 'compose.log') | Out-Null
Pop-Location
Start-Sleep -Seconds 8
& docker ps -a --format '{{.Names}}|{{.Status}}|{{.Ports}}'

# ---------- 3. 端口校验 ----------
Write-Host '[3/5] 端口校验 ...' -ForegroundColor Cyan
foreach ($pair in @(@(12100, 'ROS-TCP 桥接'), @(18190, 'ROS2 Dashboard'))) {
  $p = $pair[0]; $name = $pair[1]
  $listening = Get-NetTCPConnection -State Listen -ErrorAction SilentlyContinue | Where-Object { $_.LocalPort -eq $p }
  if ($listening) { Write-Host ("  OK  {0}  {1}" -f $p, $name) -ForegroundColor Green }
  else { Write-Host ("  --  {0}  {1} 未监听" -f $p, $name) -ForegroundColor Yellow }
}

# ---------- 4. 按需服务 ----------
Write-Host '[4/5] 按需服务 ...' -ForegroundColor Cyan
if ($Services) {
  $svc = @(
    @{ n = '数据服务 18140';      f = 'py'; a = @('-3.12', '-m', 'data_service');                     w = (Join-Path $Root 'TeachingKit') },
    @{ n = '运营后台 18150';      f = 'py'; a = @('server.py');                                      w = (Join-Path $Root 'TeachingKit\student\ops_backend') },
    @{ n = '面板模拟器 18132';    f = 'py'; a = @('server.py');                                      w = (Join-Path $Root 'Tools\EmbeddedPanelSimulator') }
  )
  foreach ($s in $svc) {
    if (Test-Path $s.w) {
      Start-Process -FilePath $s.f -ArgumentList $s.a -WorkingDirectory $s.w -WindowStyle Minimized
      Write-Host ("  启动 " + $s.n)
    } else {
      Write-Host ("  x 目录不存在: " + $s.w) -ForegroundColor Yellow
    }
  }
} else { Write-Host '  跳过（加 -Services 可启动 18140/18150/18132）' }

# ---------- 5. Unity / 虚拟机 ----------
Write-Host '[5/5] 其它 ...' -ForegroundColor Cyan
if ($Unity) {
  if (Test-Path $UnityExe) {
    Start-Process -FilePath $UnityExe -ArgumentList '-projectPath', $Root
    Write-Host '  启动 Unity 工程'
  } else { Write-Host "  x 未找到 Unity: $UnityExe" -ForegroundColor Yellow }
} else { Write-Host '  跳过 Unity（加 -Unity 可启动）' }

if ($VM) {
  if (-not (Test-Path $VBoxExe)) { Write-Host "  x 未找到 VirtualBox: $VBoxExe" -ForegroundColor Yellow }
  else {
    $running = (& 'E:\VirtualBox\VBoxManage.exe' list runningvms) -join "`n"
    if ($running -match [regex]::Escape($VMName)) { Write-Host '  虚拟机已在运行' }
    else {
      Start-Process -FilePath $VBoxExe -ArgumentList '--startvm', $VMName
      Write-Host '  启动虚拟机，等待 SSH 2222 ...'
      $ok = $false
      for ($i = 0; $i -lt 24; $i++) {
        Start-Sleep -Seconds 5
        if (Test-NetConnection -ComputerName 127.0.0.1 -Port 2222 -InformationLevel Quiet -WarningAction SilentlyContinue) { $ok = $true; break }
      }
      if ($ok) { Write-Host '  SSH 2222 已就绪（ubuntu@127.0.0.1 -p 2222）' -ForegroundColor Green }
      else { Write-Host '  SSH 2222 未就绪，请查看虚拟机窗口' -ForegroundColor Yellow }
    }
  }
} else { Write-Host '  跳过虚拟机（加 -VM 可启动 Ubuntu24.04）' }

Write-Host ''
Write-Host '完成。课程入口：http://127.0.0.1:18190  (ROS-TCP: 127.0.0.1:12100, 域 45)' -ForegroundColor Green
