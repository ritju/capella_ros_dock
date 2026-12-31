# ============================================
# 反复回充测试工具
#
# 固定执行 N 轮回充，成功或失败都继续；每轮结束无论结果如何都会执行 charging stop。
# 每轮通过 logwatch ssh 轮询设备侧 check_dock_status.sh 获取当前状态：
#   - 基线确认没有残留接触/对接；
#   - charging start 后等待 has_contact 或可识别的失败/超时；
#   - 探针返回 /charge/error_info 时记录错误码（best-effort）；
#   - 超时、启动失败等单轮失败不会中断整个测试；
#   - SSH、容器、ROS 探针等基础设施错误会终止剩余测试并返回非零退出码。
#
# 复位命令固定为 "map go <MapX> <MapY>"；MapX/MapY 是 map 坐标系下的复位坐标，
# 必须从外部传入，没有默认值。
#
# 第一个参数 -PreRelease 为必填项，用于区分 LogWatch 服务器环境：
#   $false：正式环境，保持现有 logwatch 命令不变；
#   $true：预发布环境，所有 logwatch 命令都在命令名后追加
#          -s https://tongji.noelex.net:10443
# ============================================
param(
    [Parameter(Mandatory = $true)]
    [Alias('IsPreRelease')]
    [bool]$PreRelease,

    [Parameter(Mandatory = $true)]
    [string]$LWUserName,

    [Parameter(Mandatory = $true)]
    [string]$LWPasswd,

    [Parameter(Mandatory = $true)]
    [string]$RobotSN,

    [Parameter(Mandatory = $true)]
    [double]$MapX,

    [Parameter(Mandatory = $true)]
    [double]$MapY,

    [Alias('MaxRetries', 'N')]
    [int]$Count = 5,

    [int]$SleepSeconds = 2,

    [int]$AttemptTimeoutSeconds = 240,

    [int]$PollIntervalSeconds = 2,

    [int]$ProbeSampleSeconds = 5,

    [string]$RobotUser = 'tj2022',

    [string]$ContainerName = 'capella-ros-core-1',

    [string]$RemoteScriptPath = '/tmp/capella_dock_status.sh',

    [string]$LogWatchDir = 'D:\program\LogWatch'
)

$ErrorActionPreference = 'Stop'

$PreReleaseServerUrl = 'https://tongji.noelex.net:10443'
$LogWatchGlobalArgs = @()
if ($PreRelease) {
    $LogWatchGlobalArgs = @('-s', $PreReleaseServerUrl)
}

$InvariantCulture = [System.Globalization.CultureInfo]::InvariantCulture
$LogWatchExe = Join-Path $LogWatchDir 'logwatch.exe'
$LocalStatusScript = Join-Path $PSScriptRoot 'check_dock_status.sh'

$LoginTimeoutSeconds = 60
$UploadTimeoutSeconds = 60
$ResetTimeoutSeconds = 120
$ChargeCommandTimeoutSeconds = 60

function ConvertTo-ProcessArgument {
    param(
        [string]$Value
    )

    if ($null -eq $Value) {
        return '""'
    }
    if ($Value.Length -eq 0) {
        return '""'
    }
    if ($Value -notmatch '[\s"]') {
        return $Value
    }

    # Windows CreateProcess 参数转义规则：反斜杠只在引号前需要加倍/转义。
    $sb = '"'
    $backslashes = 0
    foreach ($ch in $Value.ToCharArray()) {
        if ($ch -eq '\') {
            $backslashes++
            continue
        }
        if ($ch -eq '"') {
            $sb += ('\' * ($backslashes * 2 + 1)) + '"'
            $backslashes = 0
            continue
        }
        if ($backslashes -gt 0) {
            $sb += ('\' * $backslashes)
            $backslashes = 0
        }
        $sb += [string]$ch
    }
    if ($backslashes -gt 0) {
        $sb += ('\' * ($backslashes * 2))
    }
    $sb += '"'
    return $sb
}

function Invoke-LogWatch {
    param(
        [Parameter(Mandatory = $true)]
        [string[]]$ArgumentList,

        [int]$TimeoutSeconds = 60,

        [string]$WorkingDirectory = '',

        [string]$Executable = ''
    )

    if ([string]::IsNullOrEmpty($WorkingDirectory)) {
        $WorkingDirectory = $LogWatchDir
    }
    if ([string]::IsNullOrEmpty($Executable)) {
        $Executable = $LogWatchExe
    }

    $result = [pscustomobject]@{
        ExitCode    = -1
        StdOut      = ''
        StdErr      = ''
        TimedOut    = $false
        LaunchError = $null
    }

    if (-not (Test-Path -LiteralPath $WorkingDirectory -PathType Container)) {
        $result.LaunchError = "工作目录不存在: $WorkingDirectory"
        return $result
    }
    if (-not (Test-Path -LiteralPath $Executable -PathType Leaf)) {
        $result.LaunchError = "找不到 logwatch 可执行文件: $Executable"
        return $result
    }

    $allArgs = @()
    $allArgs += $LogWatchGlobalArgs
    $allArgs += $ArgumentList

    $quotedArgs = @()
    foreach ($arg in $allArgs) {
        $quotedArgs += (ConvertTo-ProcessArgument -Value ([string]$arg))
    }

    $psi = New-Object System.Diagnostics.ProcessStartInfo
    $psi.FileName = $Executable
    $psi.Arguments = ($quotedArgs -join ' ')
    $psi.WorkingDirectory = $WorkingDirectory
    $psi.UseShellExecute = $false
    $psi.CreateNoWindow = $true
    $psi.RedirectStandardOutput = $true
    $psi.RedirectStandardError = $true
    $psi.StandardOutputEncoding = [System.Text.Encoding]::UTF8
    $psi.StandardErrorEncoding = [System.Text.Encoding]::UTF8

    $proc = New-Object System.Diagnostics.Process
    try {
        $proc.StartInfo = $psi
        [void]$proc.Start()
    } catch {
        $result.LaunchError = $_.Exception.Message
        return $result
    }

    try {
        $stdoutTask = $proc.StandardOutput.ReadToEndAsync()
        $stderrTask = $proc.StandardError.ReadToEndAsync()
        $exited = $proc.WaitForExit($TimeoutSeconds * 1000)
        if (-not $exited) {
            $result.TimedOut = $true
            try { $proc.Kill() } catch { }
            try { [void]$proc.WaitForExit(2000) } catch { }
        } else {
            $result.ExitCode = $proc.ExitCode
        }
        if ($stdoutTask.Wait(2000)) {
            $result.StdOut = $stdoutTask.Result
        }
        if ($stderrTask.Wait(2000)) {
            $result.StdErr = $stderrTask.Result
        }
    } catch {
        $result.LaunchError = "执行 logwatch 时发生异常: $($_.Exception.Message)"
    } finally {
        try { $proc.Dispose() } catch { }
    }

    return $result
}

function Get-BriefText {
    param(
        [string]$Text,
        [int]$MaxLength = 400
    )

    if ([string]::IsNullOrWhiteSpace($Text)) {
        return ''
    }
    $line = ($Text -split '\r?\n' | Where-Object { -not [string]::IsNullOrWhiteSpace($_) } | Select-Object -First 1)
    if ($null -eq $line) {
        return ''
    }
    $line = $line.Trim()
    if ($line.Length -gt $MaxLength) {
        return $line.Substring(0, $MaxLength) + '...'
    }
    return $line
}

function Get-ProbeMarker {
    param(
        [string]$StdOut,
        [string]$StdErr
    )

    $combined = ($StdOut + [Environment]::NewLine + $StdErr)
    $lines = $combined -split '\r?\n'
    $line = ($lines | Where-Object { $_.StartsWith('DOCK_PROBE_JSON=') } | Select-Object -Last 1)
    return $line
}

function Get-DockStatus {
    param(
        [int]$SampleSeconds = -1
    )

    if ($SampleSeconds -lt 1) {
        $SampleSeconds = $ProbeSampleSeconds
    }

    $remoteCommand = "bash $RemoteScriptPath --container $ContainerName --sample-seconds $SampleSeconds"
    $commandTimeout = $SampleSeconds + 30
    $result = Invoke-LogWatch -ArgumentList @('ssh', '-c', $remoteCommand, "$RobotUser@$RobotSN") -TimeoutSeconds $commandTimeout

    if ($result.LaunchError) {
        throw "状态查询无法启动 logwatch: $($result.LaunchError)"
    }
    if ($result.TimedOut) {
        throw "状态查询超时（$commandTimeout 秒）"
    }

    $markerLine = Get-ProbeMarker -StdOut $result.StdOut -StdErr $result.StdErr
    if ([string]::IsNullOrEmpty($markerLine)) {
        $detail = Get-BriefText ($result.StdErr + [Environment]::NewLine + $result.StdOut)
        if ([string]::IsNullOrEmpty($detail)) {
            $detail = '无输出'
        }
        throw "状态查询没有返回 DOCK_PROBE_JSON（exit=$($result.ExitCode)）: $detail"
    }

    $jsonText = $markerLine.Substring('DOCK_PROBE_JSON='.Length)
    try {
        $obj = $jsonText | ConvertFrom-Json
    } catch {
        throw "状态 JSON 解析失败: $($_.Exception.Message)"
    }
    if ($null -eq $obj -or -not ($obj.PSObject.Properties.Name -contains 'ok')) {
        throw '状态 JSON 缺少 ok 字段'
    }

    return [pscustomobject]@{
        ok               = [bool]$obj.ok
        state_seen       = [bool]$obj.state_seen
        has_contact      = $obj.has_contact
        is_docking       = $obj.is_docking
        is_charging      = $obj.is_charging
        error_code       = $obj.error_code
        error_message    = $obj.error_message
        error_source     = $obj.error_source
        error_session_id = $obj.error_session_id
        stage            = $obj.stage
        message          = $obj.message
        raw              = $markerLine
    }
}

function New-AttemptResult {
    param(
        [int]$Attempt,
        [string]$Result
    )

    return [pscustomobject]@{
        Attempt         = $Attempt
        Result          = $Result
        DurationSeconds = 0.0
        ErrorCode       = $null
        ErrorMessage    = $null
        ErrorSource     = $null
        ErrorSessionId  = $null
        Reason          = ''
        LastHasContact  = $null
        LastIsDocking   = $null
        StartExitCode   = $null
        StopExitCode    = $null
        CleanupWarning  = $null
    }
}

function Show-AttemptResult {
    param(
        [Parameter(Mandatory = $true)]
        [object]$AttemptResult
    )

    $color = 'Red'
    switch ($AttemptResult.Result) {
        'SUCCESS' { $color = 'Green' }
        'TIMEOUT' { $color = 'Yellow' }
        default { $color = 'Red' }
    }

    $line = "第 $($AttemptResult.Attempt) 轮: $($AttemptResult.Result)  用时 $('{0:N1}' -f $AttemptResult.DurationSeconds)s"
    Write-Host $line -ForegroundColor $color

    if (-not [string]::IsNullOrEmpty($AttemptResult.Reason)) {
        Write-Host "    原因: $($AttemptResult.Reason)"
    }
    if ($null -ne $AttemptResult.ErrorCode -or -not [string]::IsNullOrEmpty($AttemptResult.ErrorMessage)) {
        Write-Host "    error_code=$($AttemptResult.ErrorCode), message=$($AttemptResult.ErrorMessage), source=$($AttemptResult.ErrorSource), session=$($AttemptResult.ErrorSessionId)"
    }
    if (-not [string]::IsNullOrEmpty($AttemptResult.CleanupWarning)) {
        Write-Host "    清理警告: $($AttemptResult.CleanupWarning)" -ForegroundColor Yellow
    }
}

function Show-Summary {
    param(
        [int]$Requested,
        [object[]]$Results,
        [string]$AbortMessage
    )

    $items = @($Results)
    $completed = $items.Count
    $successCount = @($items | Where-Object { $_.Result -eq 'SUCCESS' }).Count
    $failureCount = @($items | Where-Object { $_.Result -eq 'FAILURE' }).Count
    $timeoutCount = @($items | Where-Object { $_.Result -eq 'TIMEOUT' }).Count
    $startFailedCount = @($items | Where-Object { $_.Result -eq 'START_FAILED' }).Count

    Write-Host ''
    Write-Host '================ 回充测试汇总 ================' -ForegroundColor Cyan
    Write-Host "请求轮数: $Requested; 已完成轮次: $completed"
    Write-Host "结果: SUCCESS $successCount, FAILURE $failureCount, TIMEOUT $timeoutCount, START_FAILED $startFailedCount"

    $notSuccess = @($items | Where-Object { $_.Result -ne 'SUCCESS' })
    if ($notSuccess.Count -gt 0) {
        Write-Host '未成功轮次:'
        foreach ($item in $notSuccess) {
            $reason = $item.Reason
            if ([string]::IsNullOrEmpty($reason)) {
                $reason = "error_code=$($item.ErrorCode), message=$($item.ErrorMessage)"
            }
            Write-Host "  第 $($item.Attempt) 轮: $($item.Result) - $reason"
        }
    }

    if (-not [string]::IsNullOrEmpty($AbortMessage)) {
        Write-Host "测试中断: $AbortMessage" -ForegroundColor Red
    } elseif ($completed -eq $Requested) {
        Write-Host "全部请求轮次已完成（成功或失败均计入完成轮次）。" -ForegroundColor Green
    } else {
        Write-Host "测试未完成全部请求轮次。" -ForegroundColor Red
    }
}

# ---------- 参数校验 ----------
if ($Count -lt 1) {
    Write-Host 'Count 必须 >= 1' -ForegroundColor Red
    exit 1
}
if ($SleepSeconds -lt 0) {
    Write-Host 'SleepSeconds 必须 >= 0' -ForegroundColor Red
    exit 1
}
if ($AttemptTimeoutSeconds -lt 1 -or $PollIntervalSeconds -lt 1 -or $ProbeSampleSeconds -lt 1) {
    Write-Host 'AttemptTimeoutSeconds、PollIntervalSeconds、ProbeSampleSeconds 必须 >= 1' -ForegroundColor Red
    exit 1
}
if ([double]::IsNaN($MapX) -or [double]::IsInfinity($MapX) -or [double]::IsNaN($MapY) -or [double]::IsInfinity($MapY)) {
    Write-Host 'MapX/MapY 必须是有限数值' -ForegroundColor Red
    exit 1
}
if ($RemoteScriptPath -notmatch '^/[A-Za-z0-9_./-]+$') {
    Write-Host "RemoteScriptPath 不合法（只允许以 / 开头的字母、数字、_、.、/、-）: $RemoteScriptPath" -ForegroundColor Red
    exit 1
}
if ($ContainerName -notmatch '^[A-Za-z0-9_.-]+$') {
    Write-Host "ContainerName 不合法: $ContainerName" -ForegroundColor Red
    exit 1
}

$mapXText = $MapX.ToString('R', $InvariantCulture)
$mapYText = $MapY.ToString('R', $InvariantCulture)
$resetCommand = "map go $mapXText $mapYText"

$attemptResults = @()
$abortMessage = $null
$chargingMayBeActive = $false
$tempDir = $null

try {
    if (-not (Test-Path -LiteralPath $LocalStatusScript -PathType Leaf)) {
        throw "找不到设备侧脚本: $LocalStatusScript"
    }
    if (-not (Test-Path -LiteralPath $LogWatchExe -PathType Leaf)) {
        throw "找不到 logwatch 可执行文件: $LogWatchExe"
    }

    Write-Host "回充复位坐标 (map): x=$mapXText, y=$mapYText"
    Write-Host "固定复位命令: $resetCommand"
    Write-Host "测试轮数: $Count; 单轮超时: $AttemptTimeoutSeconds 秒; 状态采样: $ProbeSampleSeconds 秒; 轮询间隔: $PollIntervalSeconds 秒"
    Write-Host "设备侧脚本: $RemoteScriptPath (容器: $ContainerName)"
    if ($PreRelease) {
        Write-Host "LogWatch 服务器环境: 预发布（所有 logwatch 命令追加 -s $PreReleaseServerUrl）"
    } else {
        Write-Host 'LogWatch 服务器环境: 正式（不追加 -s）'
    }

    # 登录一次
    $login = Invoke-LogWatch -ArgumentList @('login', '-u', $LWUserName, '-p', $LWPasswd) -TimeoutSeconds $LoginTimeoutSeconds
    if ($login.LaunchError) {
        throw "logwatch 登录无法启动: $($login.LaunchError)"
    }
    if ($login.TimedOut) {
        throw "logwatch 登录超时（$LoginTimeoutSeconds 秒）"
    }
    if ($login.ExitCode -ne 0) {
        $detail = Get-BriefText ($login.StdErr + [Environment]::NewLine + $login.StdOut)
        throw "logwatch 登录失败 (exit=$($login.ExitCode)): $detail"
    }

    # 规范化换行后上传设备侧脚本（只上传一次）
    $tempDir = Join-Path ([System.IO.Path]::GetTempPath()) ('capella_dock_status_' + [Guid]::NewGuid().ToString('N'))
    [void](New-Item -ItemType Directory -Path $tempDir -Force)
    $localText = [System.IO.File]::ReadAllText($LocalStatusScript, [System.Text.Encoding]::UTF8)
    $localText = $localText -replace "`r`n", "`n" -replace "`r", "`n"
    $utf8NoBom = New-Object System.Text.UTF8Encoding($false)
    $uploadFile = Join-Path $tempDir 'check_dock_status.sh'
    [System.IO.File]::WriteAllText($uploadFile, $localText, $utf8NoBom)

    $upload = Invoke-LogWatch -ArgumentList @('scp', '-q', './check_dock_status.sh', "$RobotUser@${RobotSN}:$RemoteScriptPath") -WorkingDirectory $tempDir -TimeoutSeconds $UploadTimeoutSeconds
    if ($upload.LaunchError) {
        throw "上传设备侧脚本无法启动 logwatch: $($upload.LaunchError)"
    }
    if ($upload.TimedOut) {
        throw "上传设备侧脚本超时（$UploadTimeoutSeconds 秒）"
    }
    if ($upload.ExitCode -ne 0) {
        $detail = Get-BriefText ($upload.StdErr + [Environment]::NewLine + $upload.StdOut)
        throw "上传设备侧脚本失败 (exit=$($upload.ExitCode)): $detail"
    }
    Write-Host '设备侧脚本上传完成。'

    for ($attempt = 1; $attempt -le $Count; $attempt++) {
        $attemptStart = Get-Date
        $attemptError = $null
        $result = $null
        $startIssued = $false
        $stop = $null
        $cleanupWarning = $null

        Write-Host ''
        Write-Host ("===== 第 {0}/{1} 轮 =====" -f $attempt, $Count) -ForegroundColor Cyan

        try {
            Write-Host "复位: $resetCommand"
            $reset = Invoke-LogWatch -ArgumentList @('debug', '-c', $resetCommand, '-r', $RobotSN) -TimeoutSeconds $ResetTimeoutSeconds
            if ($reset.LaunchError) {
                throw "map go 无法启动 logwatch: $($reset.LaunchError)"
            }
            if ($reset.TimedOut) {
                throw "map go 超时（$ResetTimeoutSeconds 秒）"
            }
            if ($reset.ExitCode -ne 0) {
                $detail = Get-BriefText ($reset.StdErr + [Environment]::NewLine + $reset.StdOut)
                throw "map go 返回非零 (exit=$($reset.ExitCode)): $detail"
            }

            # 轮前基线：必须没有残留接触或残留对接
            $base = Get-DockStatus
            if (-not $base.ok) {
                throw "轮前状态探针失败: stage=$($base.stage), message=$($base.message)"
            }
            if (-not $base.state_seen) {
                throw '轮前状态探针没有收到 /charger/state'
            }
            if ($base.has_contact -or $base.is_docking) {
                throw "轮前状态不满足: has_contact=$($base.has_contact), is_docking=$($base.is_docking)"
            }

            Write-Host '执行 charging start...'
            $start = Invoke-LogWatch -ArgumentList @('charging', 'start', '-r', $RobotSN) -TimeoutSeconds $ChargeCommandTimeoutSeconds
            if ($start.LaunchError) {
                throw "charging start 无法启动 logwatch: $($start.LaunchError)"
            }
            $startIssued = $true
            $chargingMayBeActive = $true
            if ($start.TimedOut) {
                throw "charging start 超时（$ChargeCommandTimeoutSeconds 秒）"
            }

            if ($start.ExitCode -ne 0) {
                $detail = Get-BriefText ($start.StdErr + [Environment]::NewLine + $start.StdOut)
                if ([string]::IsNullOrEmpty($detail)) {
                    $detail = '无输出'
                }
                $result = New-AttemptResult -Attempt $attempt -Result 'START_FAILED'
                $result.StartExitCode = $start.ExitCode
                $result.Reason = "charging start 返回非零 (exit=$($start.ExitCode)): $detail"
            } else {
                $deadline = (Get-Date).AddSeconds($AttemptTimeoutSeconds)
                $seenDocking = $false
                $pollStart = Get-Date

                while ($true) {
                    $probe = Get-DockStatus
                    if (-not $probe.ok) {
                        throw "状态探针失败: stage=$($probe.stage), message=$($probe.message)"
                    }

                    $hasErrorInfo = ($null -ne $probe.error_code) -or
                                    ($null -ne $probe.error_message) -or
                                    ($null -ne $probe.error_source) -or
                                    ($null -ne $probe.error_session_id)

                    if ($hasErrorInfo) {
                        $result = New-AttemptResult -Attempt $attempt -Result 'FAILURE'
                        $result.ErrorCode = $probe.error_code
                        $result.ErrorMessage = $probe.error_message
                        $result.ErrorSource = $probe.error_source
                        $result.ErrorSessionId = $probe.error_session_id
                        $result.LastHasContact = $probe.has_contact
                        $result.LastIsDocking = $probe.is_docking
                        if ([string]::IsNullOrEmpty([string]$probe.error_message)) {
                            $result.Reason = "收到 /charge/error_info (code=$($probe.error_code))"
                        } else {
                            $result.Reason = [string]$probe.error_message
                        }
                        break
                    }

                    if (-not $probe.state_seen) {
                        throw '状态探针没有收到 /charger/state，也没有错误信息'
                    }

                    if ($probe.has_contact) {
                        $result = New-AttemptResult -Attempt $attempt -Result 'SUCCESS'
                        $result.LastHasContact = $probe.has_contact
                        $result.LastIsDocking = $probe.is_docking
                        break
                    }

                    if ($probe.is_docking) {
                        $seenDocking = $true
                    } elseif ($seenDocking) {
                        $result = New-AttemptResult -Attempt $attempt -Result 'FAILURE'
                        $result.LastHasContact = $probe.has_contact
                        $result.LastIsDocking = $probe.is_docking
                        $result.Reason = 'is_docking 已变为 false，但没有检测到 has_contact'
                        break
                    }

                    if ((Get-Date) -ge $deadline) {
                        $result = New-AttemptResult -Attempt $attempt -Result 'TIMEOUT'
                        $result.LastHasContact = $probe.has_contact
                        $result.LastIsDocking = $probe.is_docking
                        $result.Reason = "等待回充终态超时（$AttemptTimeoutSeconds 秒）"
                        break
                    }

                    $elapsed = ((Get-Date) - $pollStart).TotalSeconds
                    Write-Host ("  轮询 {0:N1}s: has_contact={1}, is_docking={2}" -f $elapsed, $probe.has_contact, $probe.is_docking)
                    Start-Sleep -Seconds $PollIntervalSeconds
                }
            }
        } catch {
            $attemptError = $_.Exception.Message
        } finally {
            if ($startIssued) {
                $stop = Invoke-LogWatch -ArgumentList @('charging', 'stop', '-r', $RobotSN) -TimeoutSeconds $ChargeCommandTimeoutSeconds
                $chargingMayBeActive = $false

                if ($stop.LaunchError) {
                    $cleanupWarning = "charging stop 无法启动 logwatch: $($stop.LaunchError)"
                } elseif ($stop.TimedOut) {
                    $cleanupWarning = "charging stop 超时（$ChargeCommandTimeoutSeconds 秒）"
                } elseif ($stop.ExitCode -ne 0) {
                    $detail = Get-BriefText ($stop.StdErr + [Environment]::NewLine + $stop.StdOut)
                    if ([string]::IsNullOrEmpty($detail)) {
                        $detail = '无输出'
                    }
                    $cleanupWarning = "charging stop 返回非零 (exit=$($stop.ExitCode)): $detail"
                }

                if ($null -eq $attemptError -and -not [string]::IsNullOrEmpty($cleanupWarning)) {
                    if ($stop.LaunchError -or $stop.TimedOut) {
                        $attemptError = $cleanupWarning
                    } else {
                        Write-Warning $cleanupWarning
                    }
                } elseif (-not [string]::IsNullOrEmpty($cleanupWarning)) {
                    Write-Warning $cleanupWarning
                }
            }

            if ($null -eq $result -and $null -eq $attemptError) {
                $attemptError = '本轮未产生结果'
            }

            if ($null -ne $result) {
                $result.DurationSeconds = ((Get-Date) - $attemptStart).TotalSeconds
                if ($null -ne $stop) {
                    $result.StopExitCode = $stop.ExitCode
                }
                if (-not [string]::IsNullOrEmpty($cleanupWarning)) {
                    $result.CleanupWarning = $cleanupWarning
                }
                $attemptResults += $result
                Show-AttemptResult -AttemptResult $result
            }
        }

        if ($null -ne $attemptError) {
            $abortMessage = "第 $attempt 轮: $attemptError"
            break
        }

        if ($attempt -lt $Count) {
            Start-Sleep -Seconds $SleepSeconds
        }
    }
} catch {
    if ([string]::IsNullOrEmpty($abortMessage)) {
        $abortMessage = $_.Exception.Message
    }
} finally {
    if ($chargingMayBeActive) {
        try {
            [void](Invoke-LogWatch -ArgumentList @('charging', 'stop', '-r', $RobotSN) -TimeoutSeconds $ChargeCommandTimeoutSeconds)
        } catch { }
        $chargingMayBeActive = $false
    }
    if (-not [string]::IsNullOrEmpty($tempDir) -and (Test-Path -LiteralPath $tempDir)) {
        Remove-Item -LiteralPath $tempDir -Recurse -Force -ErrorAction SilentlyContinue
    }
}

Show-Summary -Requested $Count -Results $attemptResults -AbortMessage $abortMessage

if ([string]::IsNullOrEmpty($abortMessage)) {
    exit 0
} else {
    exit 1
}
