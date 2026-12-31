# ============================================
# 循环执行 N 次，根据指定逻辑的返回结果决定是否提前中断
# ============================================
param(
    [Parameter(Mandatory = $true)]
    [string]$LWUserName,
    [Parameter(Mandatory = $true)]
    [string]$LWPasswd,
    [Parameter(Mandatory = $true)]
    [string]$RobotSN,
    [int]$MaxRetries = 5,
    [int]$SleepSeconds = 2
)

# ---------- 需要循环执行的代码块 ----------
# 把"指定行"的判断逻辑封装在这里，返回一个结果
function Invoke-Task {
    param(
        [int]$Attempt
    )

    Write-Host "`n===== 第 $Attempt 次执行 =====" -ForegroundColor Cyan

    ./logwatch debug -c "map go 1.71 36.4" -r $RobotSN
    ./logwatch charging start -r $RobotSN
    Start-Sleep -Seconds 120

    $result = (./logwatch ssh -c "bash ./test.sh" tj2022@$RobotSN | Select-Object -First 1).Trim()

    # ---- 指定行：根据这行的结果判断是否中断 ----
    if ($result -eq "True") {
        Write-Host "结果值 $result 满足条件, 任务成功" -ForegroundColor Green
        ./logwatch charging stop -r $RobotSN
        return $true    # 返回 true 表示可以提前中断
    } else {
        Write-Host "结果值 $result 不满足条件, 继续重试" -ForegroundColor Yellow
        return $false   # 返回 false 表示继续下一次循环
    }
}

Set-Location "D:\program\LogWatch"

./logwatch login -u $LWUserName -p $LWPasswd

# ---------- 主循环 ----------
for ($i = 1; $i -le $MaxRetries; $i++) {

    $success = Invoke-Task -Attempt $i

    # 根据返回结果判断是否提前中断
    if ($success) {
        Write-Host "`n>>> 条件满足，提前中断循环 <<<" -ForegroundColor Green
        break
    }

    # 如果不是最后一次，等待一段时间再重试
    if ($i -lt $MaxRetries) {
        Start-Sleep -Seconds $SleepSeconds
    }
}

# ---------- 循环结束后的处理 ----------
if ($success) {
    Write-Host "`n任务在 $i 次尝试内完成" -ForegroundColor Green
} else {
    Write-Host "`n已达最大尝试次数 $MaxRetries, 任务未完成" -ForegroundColor Red
}