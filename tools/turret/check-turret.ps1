# Runs the turret logic checks on a laptop (no robot needed).
# Uses Android Studio's Java if JAVA_HOME is not set.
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
& $javac -nowarn -d $classes @files (Join-Path $PSScriptRoot 'TurretChecks.java') 2>&1 | Out-Host
if ($LASTEXITCODE -ne 0) { throw 'Turret checks did not compile' }
& $java -cp $classes TurretChecks
if ($LASTEXITCODE -ne 0) { throw 'Turret checks failed' }
