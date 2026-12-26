$ErrorActionPreference = 'Stop'
$root = (Resolve-Path (Join-Path $PSScriptRoot '../..')).Path
$src = Join-Path $root 'TeamCode/src/main/java/org/firstinspires/ftc/teamcode'
$target = Join-Path ([System.IO.Path]::GetTempPath()) ('biobuzz-control-' + [guid]::NewGuid().ToString())
New-Item -ItemType Directory -Path $target | Out-Null
try {
    & javac -d $target (Join-Path $src 'subsystems/BallisticIntercept.java') (Join-Path $src 'subsystems/ControlExperiments.java') (Join-Path $src 'subsystems/FeedRecovery.java') (Join-Path $src 'Auton/AutoTimeBudget.java') (Join-Path $PSScriptRoot 'ControlChecks.java')
    if ($LASTEXITCODE -ne 0) { throw 'javac failed' }
    & java -cp $target ControlChecks
    if ($LASTEXITCODE -ne 0) { throw 'ControlChecks failed' }
} finally {
    # Exact newly-created temporary directory, limited to files produced by javac.
    Get-ChildItem -LiteralPath $target -File -Recurse | Remove-Item -Force
    # Empty generated package directories may remain in Temp.
}
