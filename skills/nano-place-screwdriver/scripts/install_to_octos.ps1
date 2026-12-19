param(
    [switch]$Silent
)
$ErrorActionPreference = "Stop"

$scriptsDir = Split-Path -Parent $MyInvocation.MyCommand.Definition
$skillDir   = Split-Path -Parent $scriptsDir
$skillsRoot = Split-Path -Parent $skillDir
$studioRoot = Split-Path -Parent $skillsRoot
$outerRoot  = Split-Path -Parent $studioRoot

# 1. Resolve Python runtime (Codex runtime -> DOROBOT_AISLE_PYTHON -> .venv-aisle -> PATH python)
$pyCandidates = @(
    (Join-Path $env:USERPROFILE ".cache\codex-runtimes\codex-primary-runtime\dependencies\python\python.exe"),
    $env:DOROBOT_AISLE_PYTHON,
    (Join-Path $studioRoot ".venv-aisle\Scripts\python.exe"),
    "python"
) | Where-Object { $_ }

$pyExe = $null
foreach ($c in $pyCandidates) {
    if ($c -eq "python") {
        $cmd = Get-Command python -ErrorAction SilentlyContinue
        if ($cmd) { $pyExe = $cmd.Source; break }
    } elseif (Test-Path $c) {
        $pyExe = $c
        break
    }
}

# 2. Pre-warm portable `.vendor` runtime packages (`opencv-python-headless`, `paramiko`) if missing
if ($pyExe) {
    & $pyExe -I -B -c "import sys; sys.path.insert(0, r'$scriptsDir'); import octos_tool; octos_tool._ensure_runtime_deps()" 2>$null
}

# 3. Locate all local OCtos `profiles/nano/data/skills` directories on this device and sync sibling `nano-*` skills
$octosCandidates = @()
if ($env:OCTOS_HOME) {
    $octosCandidates += (Join-Path $env:OCTOS_HOME "profiles\nano\data\skills")
}
$octosCandidates += @(
    (Join-Path $outerRoot "octos-service\octos-data\profiles\nano\data\skills"),
    (Join-Path $outerRoot "octos-data\profiles\nano\data\skills"),
    (Join-Path $outerRoot "octos\runtime-state\profiles\nano\data\skills"),
    (Join-Path $studioRoot "..\octos-service\octos-data\profiles\nano\data\skills")
)

$syncedTargets = @()
foreach ($cand in $octosCandidates) {
    $parentProfile = Split-Path -Parent $cand
    if ((Test-Path $cand) -or (Test-Path $parentProfile)) {
        $resolved = [System.IO.Path]::GetFullPath($cand)
        if ($syncedTargets -contains $resolved) { continue }
        New-Item -ItemType Directory -Force -Path $resolved | Out-Null

        foreach ($sName in @("nano-place-screwdriver", "nano-clean-trash", "nano-mobile-grasp", "nano-right-ground-grasp")) {
            $srcS = Join-Path $skillsRoot $sName
            $dstS = Join-Path $resolved $sName
            if ((Test-Path $srcS) -and ([System.IO.Path]::GetFullPath($srcS) -ne [System.IO.Path]::GetFullPath($dstS))) {
                New-Item -ItemType Directory -Force -Path $dstS | Out-Null
                robocopy $srcS $dstS /MIR /XD "output" "__pycache__" /XF "*.pyc" /NFL /NDL /NJH /NJS /NC /NS | Out-Null
            }
        }
        $syncedTargets += $resolved
    }
}

# 4. If sibling `octos-service\astra\bridge.py` exists and lacks `nano_screwdriver_run` fast-turn routing, update it safely
$refBridge = Join-Path $skillDir "references\bridge.py"
$targetBridge = Join-Path $outerRoot "octos-service\astra\bridge.py"
if ((Test-Path $refBridge) -and (Test-Path $targetBridge)) {
    $curContent = Get-Content $targetBridge -Raw -Encoding UTF8
    if ($curContent -notmatch "nano_screwdriver_run") {
        Copy-Item $refBridge $targetBridge -Force
        if (-not $Silent) {
            Write-Host "  -> Updated Astra fast-turn router: $targetBridge" -ForegroundColor Green
        }
    }
}

if (-not $Silent) {
    if ($syncedTargets.Count -gt 0) {
        Write-Host "[nano-place-screwdriver] Installed/synced into OCtos skills:" -ForegroundColor Green
        $syncedTargets | ForEach-Object { Write-Host "  -> $_" }
    } else {
        Write-Host "[nano-place-screwdriver] Self-contained skill verified in $skillDir (set OCTOS_HOME to sync into custom OCtos path)." -ForegroundColor Yellow
    }
}
exit 0
