<#
.SYNOPSIS
    setup_env_win.ps1 - Windows 原生环境自检 + 依赖安装（PowerShell 脚本）

.DESCRIPTION
    默认使用独立 runtime，与 START.cmd 相同。离线包解压后直接双击 START.cmd。
    以下创建虚拟环境的流程仅用于开发模式（-Venv 或其他安装选项）。
    作用:
      1) 确认当前运行在 Windows 原生 PowerShell（桌面版 Windows PowerShell 5.1 或 PowerShell 7）
      2) 查找可用的 Python 3（依次尝试 py 启动器、python、python3，可用 $env:PYTHON 指定）
      3) 校验版本 >= 3.8
      4) 创建项目虚拟环境 .venv（默认）或装到当前用户 Python（-System）
      5) 安装本仓库依赖，并逐个 import 验证是否真的可用
    前置条件:
      - 能联网（pip 需要下载包）
      - 不需要管理员权限（虚拟环境不需要）
      - 机械臂 / 相机硬件不参与本脚本，这里只装软件依赖
      - 执行策略若拦截本地脚本，用 -ExecutionPolicy Bypass 启动（见运行示例）
    运行（在仓库根目录下）:
      powershell -ExecutionPolicy Bypass -File setup_env_win.ps1                      # 便携环境与自检
      powershell -ExecutionPolicy Bypass -File setup_env_win.ps1 -Venv                # 开发模式：建 .venv 并装依赖
      powershell -ExecutionPolicy Bypass -File setup_env_win.ps1 -CheckOnly           # 只体检环境
      powershell -ExecutionPolicy Bypass -File setup_env_win.ps1 -System              # 装到用户 Python（--user）
      powershell -ExecutionPolicy Bypass -File setup_env_win.ps1 -Minimal             # 不装 matplotlib
      powershell -ExecutionPolicy Bypass -File setup_env_win.ps1 -WithApriltag        # 额外装 pupil-apriltags
      powershell -ExecutionPolicy Bypass -File setup_env_win.ps1 -Help                # 显示本帮助
      指定解释器: $env:PYTHON="C:\Python310\python.exe"; powershell ... -File setup_env_win.ps1
      交互 PowerShell 里也可直接: .\setup_env_win.ps1（需先允许本地脚本执行）
    风险:
      - 会创建 .venv 目录并下载 pip 包（占磁盘、需联网）
      - -System 会修改用户级 Python 环境；可能遇到权限或环境冲突
      - 不改动仓库里任何已有脚本，也不替换系统自带的 python
      - 07 的 Python 流程已支持 Windows，kalibr 和原 C++ 工程仍使用 WSL
#>

[CmdletBinding()]
param(
    [switch]$CheckOnly,
    [switch]$System,
    [switch]$Minimal,
    [switch]$WithApriltag,
    [switch]$Venv,
    [switch]$Help
)

# ---------- 输出样式 ----------
function Step([string]$msg) { Write-Host ""; Write-Host "==> $msg" }
function Log([string]$msg)  { Write-Host "[信息] $msg" -ForegroundColor Blue }
function Ok([string]$msg)   { Write-Host "[ OK ] $msg" -ForegroundColor Green }
function Warn([string]$msg) { Write-Host "[注意] $msg" -ForegroundColor Yellow }
function Err([string]$msg)  { Write-Host "[错误] $msg" -ForegroundColor Red }
function Die([string]$msg)  { Err $msg; exit 1 }

if ($Help) {
    Get-Content -LiteralPath $PSCommandPath -Encoding UTF8 |
        Select-Object -Skip 1 -First 32 |
        Where-Object { $_.Trim() -ne '' }
    exit 0
}

# ---------- 可调项 ----------
$MinMajor = 3
$MinMinor = 8
$VenvName = ".venv"
$ScriptDir = Split-Path -Parent $MyInvocation.MyCommand.Path

if (-not ($Venv -or $System -or $Minimal -or $WithApriltag)) {
    $portable = Join-Path $ScriptDir 'runtime\python.exe'
    if (-not (Test-Path -LiteralPath $portable)) {
        if ($CheckOnly) { Die '尚未准备便携环境。请完整解压离线包，或联网运行 START.cmd。' }
        & (Join-Path $ScriptDir 'windows\prepare.ps1')
    }
    & $portable -B -X utf8 -u (Join-Path $ScriptDir 'windows\launcher.py') --check
    if ($LASTEXITCODE) { Die '便携环境自检失败，请查看上方信息。' }
    Ok '双击 START.cmd 打开实验菜单。'
    exit 0
}

# ==============================================================================
# 第 1 步：确认 Windows
# ==============================================================================
Step "第 1 步 / 共 6 步：确认 Windows 环境"
if (-not $IsWindows) {
    # PowerShell 7 有 $IsWindows；Windows PowerShell 5.1 没有，下面兜底判断
    if ([System.Environment]::OSVersion.Platform -ne [System.PlatformID]::Win32NT) {
        Die "当前不是 Windows 原生环境。Linux/WSL 请用同目录的 setup_env_linux.sh（bash）。"
    }
}
$OsCaption = (Get-CimInstance Win32_OperatingSystem -ErrorAction SilentlyContinue).Caption
if (-not $OsCaption) { $OsCaption = [System.Environment]::OSVersion.VersionString }
Ok "Windows 原生环境（$OsCaption）"
Log "07 的 Python 流程已支持 Windows，kalibr 和原 C++ 工程仍使用 Linux/WSL。"

# ==============================================================================
# 第 2 步：查找 Python 3（py 启动器 / python / python3）
# ==============================================================================
Step "第 2 步 / 共 6 步：查找可用的 Python 3"

# 返回第一个满足「Python 3 且可正常执行」的解释器；输出 @{ Exe=...; Args=... }
function Find-Python {
    param([string]$Specified)

    $candidates = @()
    if (-not [string]::IsNullOrEmpty($Specified)) {
        $candidates += @{ Exe = $Specified; Args = @() }
    }
    # 优先用 py 启动器锁定 3.8-3.11（pymycobot 4.0.8 与实验验证环境一致）；
    # 裸 python 往往是最新版（如 3.13/3.14），装 4.0.8 易失败，故排在后面。
    $candidates += @{ Exe = "py"; Args = @("-3.10") }
    $candidates += @{ Exe = "py"; Args = @("-3.11") }
    $candidates += @{ Exe = "py"; Args = @("-3.9") }
    $candidates += @{ Exe = "py"; Args = @("-3.8") }
    $candidates += @{ Exe = "python"; Args = @() }
    $candidates += @{ Exe = "py"; Args = @("-3") }
    $candidates += @{ Exe = "python3"; Args = @() }

    foreach ($c in $candidates) {
        $cmd = Get-Command $c.Exe -ErrorAction SilentlyContinue
        if (-not $cmd) { continue }
        # 排除微软商店的占位符（WindowsApps\python3.exe，0 字节，执行会跳转商店而非真跑 Python）
        if ($cmd.Source -like "*\WindowsApps\*") { continue }
        $testArgs = $c.Args + @("-c", "import sys; sys.exit(0 if sys.version_info[0] == 3 else 1)")
        & $c.Exe @testArgs *> $null
        if ($LASTEXITCODE -eq 0) {
            return $c
        }
    }
    return $null
}

$found = Find-Python -Specified $env:PYTHON
if (-not $found) {
    Warn "没有找到任何可用的 Python 3。请先安装："
    Write-Host "  到 python.org 下载 Python 3.8-3.11，安装时勾选 'Add Python to PATH'，"
    Write-Host "  然后重开 PowerShell 再运行；或改用 WSL 跑 bash setup_env_linux.sh。"
    Write-Host "  也可设置解释器后重试：  `$env:PYTHON=`"C:\Python310\python.exe`""
    exit 1
}
$Py = $found.Exe
$PyArgs = $found.Args
Ok "找到 Python 解释器：$Py  $($PyArgs -join ' ')"

# 统一调用找到的解释器
function Invoke-Py {
    param([Parameter(ValueFromRemainingArguments = $true)][string[]]$PyCallArgs)
    & $Py @PyArgs @PyCallArgs
}

# ==============================================================================
# 第 3 步：校验版本
# ==============================================================================
Step "第 3 步 / 共 6 步：校验 Python 版本（要求 >= $MinMajor.$MinMinor）"
$verOk = Invoke-Py -c "import sys; sys.exit(0 if sys.version_info >= ($MinMajor, $MinMinor) else 1)"
if ($LASTEXITCODE -ne 0) {
    $pyVer = (Invoke-Py -c "import sys; print('.'.join(map(str, sys.version_info[:3])))" 2>$null)
    Warn "当前 Python 版本过低（$pyVer），需要 3.8 或更高。请安装 Python 3.10 后重开终端。"
    exit 1
}
$pyVer = (Invoke-Py -c "import sys; print('.'.join(map(str, sys.version_info[:3])))" 2>$null)
Ok "版本合格：$pyVer"

# 提前预警：pymycobot 4.0.8 在 3.12+ 常无预编译包，避免装到一半才失败
$pyMajor = [int]($pyVer.Split('.')[0])
$pyMinor = [int]($pyVer.Split('.')[1])
if ($pyMajor -gt 3 -or ($pyMajor -eq 3 -and $pyMinor -ge 12)) {
    Warn "Python $pyVer 较新，pymycobot==4.0.8 可能在安装时失败；建议装 3.10/3.11 后设 `$env:PYTHON 重跑（详见失败提示）。"
}

# 只体检模式到这里结束
if ($CheckOnly) {
    Write-Host ""
    Ok "环境体检完成（-CheckOnly：未创建虚拟环境、未安装任何包）"
    Log "识别结果：OS=Windows   Python=$Py $($PyArgs -join ' ') ($pyVer)"
    exit 0
}

# ==============================================================================
# 第 4 步：确认 pip 可用
# ==============================================================================
Step "第 4 步 / 共 6 步：确认 pip 可用"
Invoke-Py -m pip --version *> $null
if ($LASTEXITCODE -ne 0) {
    Log "当前 Python 没有 pip，尝试用 ensurepip 补装..."
    Invoke-Py -m ensurepip --user *> $null
    if ($LASTEXITCODE -eq 0) {
        Ok "ensurepip 补装成功"
    } else {
        Warn "ensurepip 也失败了，请重装 Python 时勾选 'pip'，再重开终端。"
        exit 1
    }
}

# ==============================================================================
# 第 5 步：准备安装目标（虚拟环境 or 用户环境）
# ==============================================================================
Step "第 5 步 / 共 6 步：准备安装目标"

if (-not $System) {
    $VenvDir = Join-Path $ScriptDir $VenvName
    $VenvPy = Join-Path $VenvDir "Scripts\python.exe"
    $PyFinal = $VenvPy
    $PyFinalArgs = @()

    if (Test-Path $VenvPy) {
        Ok "复用已有虚拟环境：$VenvDir"
    } else {
        Log "创建新虚拟环境：$VenvDir"
        Invoke-Py -m venv $VenvDir *> $null
        if ($LASTEXITCODE -ne 0 -or -not (Test-Path $VenvPy)) {
            Warn "创建虚拟环境失败，请重装 Python 时勾选 venv 支持，或加 -System 跳过虚拟环境。"
            exit 1
        }
        Ok "虚拟环境已创建"
    }
} else {
    $PyFinal = $Py
    $PyFinalArgs = $PyArgs
    Warn "-System 模式：依赖装到用户级 Python（--user）；若与其他项目冲突，请改用默认的 .venv 模式。"
}

function Invoke-Pip {
    param([Parameter(ValueFromRemainingArguments = $true)][string[]]$PipCallArgs)
    if ($System) {
        & $PyFinal @PyFinalArgs -m pip install --user @PipCallArgs
    } else {
        & $PyFinal @PyFinalArgs -m pip @PipCallArgs
    }
}

# ==============================================================================
# 第 6 步：安装依赖 + 验证
# ==============================================================================
Step "第 6 步 / 共 6 步：安装依赖并验证"

if (-not $System) {
    Invoke-Pip install --upgrade pip *> $null
    if ($LASTEXITCODE -eq 0) { Ok "pip 已升级到最新版" } else { Warn "pip 升级失败（不影响后续安装，继续）" }
}

# pymycobot 锁 4.0.8：实验代码按此版本写就；装最新版可能与代码假设不符
$PyMycobotVer = "4.0.8"
$Pkgs = @("numpy", "opencv-python", "pymycobot==$PyMycobotVer", "pyserial")
if (-not $Minimal) { $Pkgs += "matplotlib" }

Log "准备安装：$($Pkgs -join ' ')"
Invoke-Pip install @Pkgs
if ($LASTEXITCODE -ne 0) {
    Warn "依赖安装失败。常见原因与处理顺序："
    Write-Host "  1) pymycobot==$PyMycobotVer 在 Python 3.12/3.13 上可能没有预编译包；换 3.8-3.11 重试。"
    Write-Host "  2) 网络问题：设置国内镜像后重试，例如"
    Write-Host "     `$env:PIP_INDEX_URL=`"https://pypi.tuna.tsinghua.edu.cn/simple`""
    Write-Host "  3) 权限冲突：改用默认的 .venv 模式（去掉 -System）。"
    exit 1
}
Ok "必需依赖安装完成"

if ($WithApriltag) {
    Log "安装 07 的兜底检测后端 pupil-apriltags..."
    Invoke-Pip install pupil-apriltags
    if ($LASTEXITCODE -eq 0) { Ok "pupil-apriltags 安装完成" } else { Warn "pupil-apriltags 安装失败；不影响其他实验。" }
}

# 逐个 import 验证
Step "验证：逐个 import 关键模块"
$checkCode = @'
import sys
mods = ["numpy", "cv2", "pymycobot", "serial"]
try:
    import matplotlib
    mods.append("matplotlib")
except ImportError:
    print("[skip] matplotlib not installed (-Minimal mode, OK for 08/09/11)")
for name in mods:
    try:
        __import__(name)
        print("[ OK ] import %s" % name)
    except Exception as e:
        print("[FAIL] import %s -> %s" % (name, e))
        sys.exit(1)
print("[ OK ] Python %s" % sys.version.split()[0])
'@
$checkCode | & $PyFinal @PyFinalArgs -
if ($LASTEXITCODE -ne 0) { Die "import 验证失败，请检查上面的报错。" }

# ==============================================================================
# 完成：打印后续使用说明
# ==============================================================================
Write-Host ""
Ok "全部完成！环境已经就绪。"
if (-not $System) {
    Write-Host ""
    Write-Host "以后每次开新 PowerShell，先激活虚拟环境再跑实验脚本："
    Write-Host "  cd `"$ScriptDir`""
    Write-Host "  .\.venv\Scripts\Activate.ps1"
    Write-Host "  python -u 08_抓得准_比例尺\scale_k.py --help"
    Write-Host "  （若激活脚本被执行策略拦截：先执行一次 Set-ExecutionPolicy -Scope CurrentUser RemoteSigned）"
    Write-Host "  （退出虚拟环境：deactivate）"
} else {
    Write-Host ""
    Write-Host "依赖已装到用户 Python，可直接运行（无需激活）："
    Write-Host "  python -u 08_抓得准_比例尺\scale_k.py --help"
}

Write-Host ""
Write-Host "=================================================================="
Write-Host "Windows 硬件准备（pip 装不了的部分）"
Write-Host "=================================================================="
Write-Host "  - 串口：先装 CH340 / CP210x 驱动（看底座数据线芯片），"
Write-Host "    设备管理器 > 端口(COM 和 LPT) 里看端口号，用 --port COMx（如 COM5）或环境变量指定："
Write-Host "    `$env:MYCOBOT_PORT=`"COM5`""
Write-Host "  - 相机是 UVC 免驱；识别不到就换 --cam 1。"
Write-Host "  - 07 的 Python 流程可用 START.cmd，C++ 工程和 kalibr 仍使用 Linux/WSL。"
Write-Host ""
Write-Host "通用确认：机械臂上电、底座屏幕停在 Atom:ok、串口没被其他程序占用。"
Write-Host "自检可跑：python -u 01_基础与诊断\check_status.py"
Log "本脚本只装 Python 依赖；驱动需按上面手动完成，各实验细节见其 README。"
