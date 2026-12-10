# Runs the turret logic checks on a laptop (no robot needed).
#   check-turret.ps1             pass/fail checks
#   check-turret.ps1 -Benchmark  how accurate the auto-tune is on 60 random realistic turrets
# Uses Android Studio's Java if JAVA_HOME is not set.
param([switch]$Benchmark)
$ErrorActionPreference = 'Stop'
$repoRoot = (Resolve-Path (Join-Path $PSScriptRoot '../..')).Path
$classes = Join-Path $repoRoot 'build/turret-checks'
New-Item -ItemType Directory -Force -Path $classes | Out-Null
$javaHome = if ($env:JAVA_HOME) { $env:JAVA_HOME } else { 'C:\Program Files\Android\Android Studio\jbr' }
$javac = Join-Path $javaHome 'bin/javac.exe'
$java = Join-Path $javaHome 'bin/java.exe'
$source = Join-Path $repoRoot 'TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems'
$files = @('TurretMath.java', 'TurretPid.java', 'TurretSafety.java', 'TurretSwitchLogic.java', 'TurretAutoTune.java') |
    ForEach-Object { Join-Path $source $_ }
$tests = @('TurretSim.java', 'TurretChecks.java', 'TurretTuneBenchmark.java') | ForEach-Object { Join-Path $PSScriptRoot $_ }
& $javac -nowarn -d $classes @files @tests 2>&1 | Out-Host
if ($LASTEXITCODE -ne 0) { throw 'Turret checks did not compile' }
$main = if ($Benchmark) { 'TurretTuneBenchmark' } else { 'TurretChecks' }
& $java -cp $classes $main
if ($LASTEXITCODE -ne 0) { throw 'Turret checks failed' }
