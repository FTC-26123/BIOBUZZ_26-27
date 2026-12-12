# Checks every autonomous path against the field (walls, Hive frame, flower pots, parked teammate, parking rules).
# Run after changing anything in Auton/AutoField.java or the robot size / parking / garden numbers in AutoConfig.
$ErrorActionPreference = 'Stop'
$repo = (Resolve-Path (Join-Path $PSScriptRoot '../..')).Path
$out = Join-Path $repo 'build/auto-route-checks'
New-Item -ItemType Directory -Force $out | Out-Null
$jbr = 'C:/Program Files/Android/Android Studio/jbr/bin'
$javac = if ($env:JAVA_HOME) { Join-Path $env:JAVA_HOME 'bin/javac.exe' } elseif (Test-Path $jbr) { "$jbr/javac.exe" } else { 'javac' }
$java = if ($env:JAVA_HOME) { Join-Path $env:JAVA_HOME 'bin/java.exe' } elseif (Test-Path $jbr) { "$jbr/java.exe" } else { 'java' }
$auton = Join-Path $repo 'TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Auton'
& $javac -d $out (Join-Path $auton 'AutoField.java') (Join-Path $auton 'AutoConfig.java') (Join-Path $PSScriptRoot 'AutoRouteChecks.java')
if ($LASTEXITCODE) { throw 'Route checks did not compile' }
& $java -cp $out AutoRouteChecks
if ($LASTEXITCODE) { throw 'Route checks FAILED' }
