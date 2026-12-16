# SPDX-License-Identifier: Apache-2.0
# Optional, explicit setup only. Status is the default; no automatic install.
[CmdletBinding()]
param([ValidateSet('Install','Start','Status','Disable','Remove')][string]$Action = 'Status')
$ErrorActionPreference = 'Stop'
$name = 'Bird3 public CFD watcher'
$root = Split-Path -Parent $PSScriptRoot
$off = Join-Path $PSScriptRoot 'watcher.off'
$job = Get-ScheduledTask -TaskName $name -TaskPath '\' -ErrorAction SilentlyContinue
$script = Join-Path $PSScriptRoot 'watch.py'
if ($job -and ($job.Actions.WorkingDirectory -ne $root -or $job.Actions.Arguments -ne ('-B "' + $script + '"'))) {
    throw 'Another installation owns this task. Manage it from its original folder.'
}
switch ($Action) {
    'Install' {
        if ($job) { throw 'Task already registered.' }
        if (-not (Test-Path (Join-Path $root 'work/release.sha256'))) {
            throw 'Prepare this copy with the public launcher first.'
        }
        $python = & py -3 -B -c "print(__import__('sys').executable)"
        if ($LASTEXITCODE -ne 0) { throw 'Python 3.11 or newer required.' }
        $pythonw = Join-Path (Split-Path -Parent $python) 'pythonw.exe'
        if (-not (Test-Path $pythonw)) { throw 'Install Windows Python with pythonw support.' }
        $user = [System.Security.Principal.WindowsIdentity]::GetCurrent().Name
        $run = New-ScheduledTaskAction -Execute $pythonw -Argument ('-B "' + $script + '"') -WorkingDirectory $root
        $trigger = New-ScheduledTaskTrigger -AtLogOn -User $user
        $who = New-ScheduledTaskPrincipal -UserId $user -LogonType Interactive -RunLevel Limited
        $opts = New-ScheduledTaskSettingsSet -MultipleInstances IgnoreNew -ExecutionTimeLimit ([TimeSpan]::Zero) `
            -AllowStartIfOnBatteries -DontStopIfGoingOnBatteries
        Register-ScheduledTask -TaskName $name -TaskPath '\' -Action $run -Trigger $trigger -Principal $who -Settings $opts
    }
    'Start' {
        if (-not $job) { throw 'Install the task first.' }
        if (Test-Path $off) { throw 'Watcher is disabled. Review status before rearming.' }
        Start-ScheduledTask -TaskName $name -TaskPath '\'
    }
    'Status' {
        if ($job) { $job | Select-Object TaskName, State } else { 'Not installed' }
        $status = Join-Path $PSScriptRoot 'status.json'
        if (Test-Path $status) { Get-Content $status -Raw }
    }
    'Disable' {
        if (-not (Test-Path $off)) { New-Item -ItemType File -Path $off | Out-Null }
        if ($job) { Disable-ScheduledTask -TaskName $name -TaskPath '\' }
        'Wait for the watcher and the supervisor to finish. No process is terminated.'
    }
    'Remove' {
        if (-not $job) { throw 'No task installed.' }
        if ($job.State -ne 'Disabled' -or -not (Test-Path $off)) { throw 'Disable first.' }
        if (Test-Path (Join-Path $root 'work/active.lock')) { throw 'Supervisor is still active.' }
        $status = Join-Path $PSScriptRoot 'status.json'
        if ((Test-Path $status) -and (Get-Content $status -Raw | ConvertFrom-Json).watcher -eq 'running') {
            throw 'Watcher has not confirmed its exit. Check status first.'
        }
        Unregister-ScheduledTask -TaskName $name -TaskPath '\' -Confirm:$true
    }
}
