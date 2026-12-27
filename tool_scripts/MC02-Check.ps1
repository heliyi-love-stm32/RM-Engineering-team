# 支持五电机 CAN1 送料版以及原四电机版 Debug ELF。
# 不运行、暂停、复位或下载程序，不写入目标内存。所有地址取自相配的 Debug ELF。
$ErrorActionPreference = 'Stop'
$client = [System.Net.Sockets.TcpClient]::new()
function Read-OzoneReply {
    param([string]$Query)
    if ($Query -notmatch '^(Debug\.IsHalted\(\)|Elf\.GetEntryPointPC\(\)|Target\.ReadU32\(0x(0800|2000)[0-9A-Fa-f]{4}\))$') {throw "拒绝非只读操作"}
    $writer.WriteLine($Query)
    $reply = $reader.ReadLine()
    if ($Query.StartsWith('Target.')) {
        if ($reply -match 'returns 0x0*4,\s*data is 0x([a-f0-9]+)') {return [Convert]::ToUInt32($Matches[1],16)}
    } elseif ($reply -match 'returns 0x([a-f0-9]+)') {return [Convert]::ToUInt32($Matches[1],16)}
    throw "未能读取主控。请检查 MC02 供电、J-Link 与 Ozone 的调试连接。本次数据不能用于判断电机状态。"
}
function Read-BenchWord([uint32]$Address) {
    Read-OzoneReply ('Target.ReadU32(0x{0:X8})' -f $Address)
}
function Read-WheelPair([uint32]$Address) {
    $bytes=[BitConverter]::GetBytes([uint32](Read-BenchWord $Address))
    [BitConverter]::ToInt16($bytes,0)
    [BitConverter]::ToInt16($bytes,2)
}
function Show-WheelStartup {
    $sequence=Read-BenchWord (0x200008F4 + $ramOffset)
    $count=Read-BenchWord (0x200008F8 + $ramOffset)
    if ($count -gt 16) {throw '启动记录数量异常，请核对固件。'}
    if ($count -eq 0) {
        Write-Output '本次开机尚无启动记录。未通过启动条件的上拨不会生成记录。'
        return
    }
    $samples=for ($i=0; $i -lt $count; $i++) {
        $address=(0x200008FC + $ramOffset) + 16*$i
        $header=Read-WheelPair $address
        $rpm=Read-WheelPair ($address+4)
        $amps=Read-WheelPair ($address+8)
        $cmd=Read-WheelPair ($address+12)
        [pscustomobject][ordered]@{
            ms=$header[0]
            RPM1=if ($header[1] -band 1) {[math]::Round($rpm[0]*187/3591,2)} else {'--'}
            Cmd1=$cmd[0]
            I1=if ($header[1] -band 1) {$amps[0]} else {'--'}
            RPM2=if ($header[1] -band 2) {[math]::Round($rpm[1]*187/3591,2)} else {'--'}
            Cmd2=$cmd[1]
            I2=if ($header[1] -band 2) {$amps[1]} else {'--'}
        }
    }
    $codes=[BitConverter]::GetBytes([uint32](Read-BenchWord (0x200008F0 + $ramOffset)))
    $ms=Read-BenchWord (0x200008E0 + $ramOffset)
    $rpm=Read-WheelPair (0x200008E4 + $ramOffset)
    $amps=Read-WheelPair (0x200008E8 + $ramOffset)
    $cmd=Read-WheelPair (0x200008EC + $ramOffset)
    if ($sequence -ne (Read-BenchWord (0x200008F4 + $ramOffset)) -or (Read-BenchWord $tickAddress) -lt $r.Tick) {
        throw '采集时主控重启或发生新一次启动，本次记录已丢弃。'
    }
    Write-Output "第 $sequence 次启动，按外轴 RPM 显示。Cmd 是上周期电流指令，I 是反馈电流，单位为原始计数。-- 表示反馈无效。"
    $samples | Format-Table -AutoSize | Out-String -Width 120 | Write-Output
    if ($codes[0] -or $codes[1]) {
        $labels=@('正常','反馈丢失','过热','过流','超速','堵转','转速偏差','启动超时','发送失败')
        Write-Output "启动后 $ms ms 触发双轮保护。反馈丢失时对应速度和电流为最后收到的数值。"
        foreach ($j in 0,1) {
            Write-Output ('{0} 号 {1}，外轴 {2:N2} RPM，指令 {3}，反馈电流 {4}' -f ($j+1),$labels[$codes[$j]],($rpm[$j]*187/3591),$cmd[$j],$amps[$j])
        }
    }
}
function Get-MotorSample {
    $g=[BitConverter]::GetBytes([uint32](Read-BenchWord (0x2000077C + $groupShift)))
    $flags=[BitConverter]::GetBytes([uint32](Read-BenchWord (0x20000780 + $groupShift)))
    $a=[BitConverter]::GetBytes([uint32](Read-BenchWord (0x200007A8 + $djiOffset)))
    $b=[BitConverter]::GetBytes([uint32](Read-BenchWord (0x200007CC + $djiOffset)))
    [pscustomobject][ordered]@{
        Tick=Read-BenchWord $tickAddress
        DBUS=Read-BenchWord (0x20000660 + $ioShift)
        Switch=(Read-BenchWord (0x20000678 + $ioShift)) -band 255
        State=$g[0]; Failures=$flags[0]
        DM5=$flags[1]
        DLC1=$a[0]; Count1=$a[1]
        DLC2=$b[0]; Count2=$b[1]
        Fresh1=((Read-BenchWord $feedback1) -shr 8) -band 255
        Fresh2=((Read-BenchWord $feedback2) -shr 8) -band 255
        CAN1Fault=Read-BenchWord (0x200000D4 + $ioShift)
        Stopped=$flags[2]; Running=$g[2]; GroupFault=$g[1]; WheelFault=$g[3]
    }
}

try {
    $client.ReceiveTimeout = 2000
    $client.SendTimeout = 2000
    try { $client.Connect('127.0.0.1',19200) } catch {throw '未连接到本机 Ozone 的 19200 端口。'}
    $stream=$client.GetStream()
    $reader=[IO.StreamReader]::new($stream,[Text.Encoding]::ASCII)
    $writer=[IO.StreamWriter]::new($stream,[Text.Encoding]::ASCII)
    $writer.AutoFlush=$true
    $writer.NewLine=[string][char]10
    $greeting=$reader.ReadLine()
    if ($greeting -notmatch 'Ozone') {throw '请先打开 Ozone 并确认调试会话已连接。'}
    if ((Read-OzoneReply 'Debug.IsHalted()') -ne 0) {throw 'CPU 暂停，程序不会更新反馈。此工具不会启动主控。'}
    $entry=Read-OzoneReply 'Elf.GetEntryPointPC()'
    # Ready50 and PitchDM4 share the reset vector. Check code before using RAM addresses.
    $noStall=$entry -eq 0x08017AFC
    $multi=($entry -eq 0x08017B6C) -or $noStall
    $dm5Fast=($entry -eq 0x0801770C) -or $multi
    $dm5Load=($entry -eq 0x080176EC) -or $dm5Fast
    $ready50=($entry -eq 0x0801747C) -and ((Read-BenchWord 0x08003B84) -eq [Convert]::ToUInt32('B084B580',16))
    $posBuild=$entry -eq 0x080174BC
    $pitchBuild=($entry -eq 0x0801747C) -or $posBuild -or $dm5Load
    $tuneBuild=($entry -eq 0x0801615C) -or $pitchBuild
    $relayBuild=($entry -eq 0x0801600C) -or $tuneBuild
    $holdBuild=($entry -eq 0x080160BC) -or $relayBuild
    $feedBuild=($entry -eq 0x08015E6C) -or $holdBuild
    $ioShift=if ($pitchBuild) {0x50} else {0}
    $groupShift=if ($pitchBuild) {0x58} elseif ($holdBuild) {8} else {0}
    $loadBuild=$entry -eq 0x080157AC
    $brushBuild=($entry -eq 0x080156DC) -or $loadBuild -or $feedBuild
    $ramOffset=if ($pitchBuild) {0x260} elseif ($feedBuild) {0x94 + $groupShift} elseif ($brushBuild) {0x14} else {0}
    $fastBuild=$entry -eq 0x0801573C
    $offset=if ($fastBuild -or $brushBuild) {0x14} else {0}
    $groupAddr=if ($brushBuild) {0x08003424} else {0x08003404 + $offset}
    $assistAddr=if ($loadBuild) {0x08004568} elseif ($brushBuild) {0x080044A0} else {0x080044E0 + $offset}
    $djiOffset=if ($pitchBuild) {0x214} elseif ($feedBuild) {0x48 + $groupShift} else {$ramOffset}
    $edgeBase=if ($feedBuild) {0x200007B8 + $groupShift} else {0x20000784}
    $axisAddr=if ($feedBuild) {0x08002A18} else {0x0800299C + $offset}
    $logAddr=if ($feedBuild) {0x08004088} else {0x08003B10 + $offset}
    if ($feedBuild) {
        $groupAddr=0x08003888
        $assistAddr=0x08004AC8
    }
    if ($holdBuild) {
        $groupAddr=0x08003ACC
        $logAddr=0x080042CC
        $assistAddr=0x08004D0C
    }
    if ($relayBuild) {
        $groupAddr=0x08003B0C
        $logAddr=0x0800434C
        $assistAddr=0x08004D8C
    }
    if ($tuneBuild) {
        $groupAddr=0x08003B74
        $logAddr=0x080043B4
        $assistAddr=0x08004ED0
    }
    if ($pitchBuild) {
        $groupAddr=0x08003B90
        $logAddr=0x08005674
        $assistAddr=0x080061C0
    }
    if ($posBuild) {
        $axisAddr=0x08002A34
        $groupAddr=0x08003BAC
        $logAddr=0x080056AC
        $assistAddr=0x080061F8
    }
    if ($ready50) {
        $axisAddr=0x08002A34
        $groupAddr=0x08003B84
        $logAddr=0x080056B0
        $assistAddr=0x080061C4
    }
    if ($dm5Load) {
        $axisAddr=0x08002A34
        $groupAddr=0x08003BC8
        $logAddr=0x080056F4
        $assistAddr=0x08006208
    }
    $relayAddress=0x200007D4 + $ioShift
    if ($multi) {
        $axisAddr=0x08002A50
        $groupAddr=0x08003BF8
        $logAddr=0x08005764
        $limit350=$noStall -and ((Read-BenchWord 0x08005E90) -eq 0x44E10000)
        $assistAddr=if ($limit350) {0x08006204} elseif ($noStall) {0x08006208} else {0x08006278}
        $edgeBase=0x2000080C
        $relayAddress=0x20000820
        $djiOffset=0x210
        $ramOffset=0x25C
    }
    $logSignature=if ($pitchBuild) {'B086B580'} else {'B087B480'}
    $assistBuild=($entry -eq 0x0801571C) -or $fastBuild -or $brushBuild
    $newBuild=($entry -eq 0x0801554C) -or $assistBuild
    if (($entry -ne 0x0801531C -and -not $newBuild) -or
        (Read-BenchWord 0x08000004) -ne ($entry+1) -or
        (Read-BenchWord $axisAddr) -ne [Convert]::ToUInt32('B08FB590',16) -or
        (Read-BenchWord $groupAddr) -ne [Convert]::ToUInt32('B084B580',16) -or
        ($assistBuild -and (Read-BenchWord $assistAddr) -ne [Convert]::ToUInt32('B087B480',16)) -or
        ($newBuild -and (Read-BenchWord $logAddr) -ne [Convert]::ToUInt32($logSignature,16))) {
        throw 'Ozone、主控与支持的 Debug 固件不匹配，已停止读取。'
    }
    if ($newBuild) {
        if ($entry -eq 0x08017B6C -or $noStall) {
            $tripAddr=if ($noStall) {0x08005E90} else {0x08005EA8}
            $trip=[BitConverter]::ToSingle([BitConverter]::GetBytes([uint32](Read-BenchWord $tripAddr)),0)
            $speed=[BitConverter]::ToSingle([BitConverter]::GetBytes([uint32](Read-BenchWord ($tripAddr + 16))),0)
            Write-Output ('主控 Flash 过流阈值 {0:F0}，外轴超速阈值 {1:F0} RPM。' -f $trip,($speed*187/3591))
        }
        $tickAddress=if ($multi) {0x20002858} elseif ($dm5Load) {0x2000283C} elseif ($pitchBuild) {0x20002828} elseif ($tuneBuild) {0x20002204} elseif ($relayBuild) {0x200021F8} elseif ($feedBuild) {0x2000223C + $groupShift} elseif ($loadBuild) {0x200021B4} else {0x2000219C + $ramOffset}
        $feedback1=(0x20000A00 + $ramOffset)
        $feedback2=(0x20000A20 + $ramOffset)
        if ($noStall) {Write-Output '识别到 3508 无独立堵转判定版。'} elseif ($multi) {Write-Output '识别到 5 号多圈测试版。'} elseif ($dm5Fast) {Write-Output '识别到 DM5 正转提速版。'} elseif ($dm5Load) {Write-Output '识别到 DM5 带载超时和反拨确认版。'} elseif ($ready50) {Write-Output '识别到双轮外轴各超过 50 RPM 达速版。'} elseif ($posBuild) {Write-Output '识别到 DM5 位置速度模式版，控制 ID 0x105。'} elseif ($pitchBuild) {Write-Output '识别到 Pitch DM4 增益调整版。'} elseif ($tuneBuild) {Write-Output '识别到 PA2 继电器版，带短时波动确认。'} elseif ($relayBuild) {Write-Output '识别到 PA2 继电器版。'} elseif ($holdBuild) {Write-Output '识别到五电机 CAN1 云台保持版。'} elseif ($feedBuild) {Write-Output '识别到五电机 CAN1 送料版。'} elseif ($loadBuild) {Write-Output '识别到四电机毛刷负载版，启动上限 2 秒。'} elseif ($brushBuild) {Write-Output '识别到独立毛刷版，左拨杆中档上拨切换启停。'} elseif ($fastBuild) {Write-Output '识别到 33 RPM 快速启动版，兼容滚轮零值。'} elseif ($assistBuild) {Write-Output '识别到 33 RPM 版，2 号带短时起步助力。'} else {Write-Output '识别到 33 RPM 版，未增加 2 号起步助力。'}
    } else {
        $tickAddress=0x20002094
        $feedback1=(0x200008F8 + $ramOffset)
        $feedback2=0x20000918
        Write-Output '识别到旧版 30 RPM，未提供启动过程记录。'
    }
    $rows=@(Get-MotorSample; Start-Sleep -Milliseconds 173; Get-MotorSample; Start-Sleep -Milliseconds 319; Get-MotorSample)
    $r=$rows[-1]
    if ($rows[0].Tick -ge $rows[1].Tick -or $rows[1].Tick -ge $r.Tick -or (Read-OzoneReply 'Debug.IsHalted()') -ne 0) {
        throw '主控计时未连续增长，可能暂停、重启或断连。请检查 Ozone 会话后重采。'
    }
    if ($feedBuild) {
        $guards=@('等待失能确认','已确认失能','等待使能确认','已确认使能')
        $axisState=[BitConverter]::GetBytes([uint32](Read-BenchWord (0x20000708 + $ioShift)))
        $axisErr=[BitConverter]::GetBytes([uint32](Read-BenchWord (0x20000704 + $ioShift)))
        foreach ($i in 0,1) {
            $trips=Read-BenchWord (0x20000714 + $ioShift + 4*$i)
            $txErr=Read-BenchWord (0x200006E8 + $ioShift + 4*$i)
            $feedback=if ($axisErr[$i] -eq 255) {'反馈无效'} else {'状态码 0x{0:X}' -f $axisErr[$i]}
            Write-Output "$($i+3) 号 $($guards[$axisState[$i]])，$feedback，累计保护停机 $trips 次，MIT 发送失败 $txErr 次。"
        }
        $states=@('空闲','等待毛刷达速或 5 号失能确认','就绪或到位保持','等待送料使能','正转','等待反转前失能','等待反转前使能','反转','送料故障','组故障','送料锁定')
        if ($r.DM5 -ge $guards.Count -or $r.State -ge $states.Count) {throw '五电机状态异常，请核对固件。'}
        if ($multi) {
            $ok=(Read-BenchWord 0x20000CEC) -band 255
            $good=Read-BenchWord 0x20000CE4
            $bad=Read-BenchWord 0x20000CE8
            Write-Output "5 号多圈位置有效标志 $ok，累计有效读数 $good，异常读数 $bad。"
            if ($ok) {
                $angle=[BitConverter]::ToSingle([BitConverter]::GetBytes([uint32](Read-BenchWord 0x20000CE0)),0)
                Write-Output "寄存器 0x50 当前角度 $angle rad。"
            }
        }
        $rx=Read-BenchWord (0x2000078C + $groupShift)
        $valid=if (($rx -band 0xFF00) -eq 0x100) {'有效'} else {'缺失或超时'}
        Write-Output "CAN1 上 5 号 0x15 反馈$valid，$($guards[$r.DM5])。"
        Write-Output "组状态为 $($states[$r.State])，连续失败 $($r.Failures) 次。"
    } else {
        if ($r.DM5 -ne 255) {throw '没有读到四电机版初始化标志，请检查固件版本、任务及调试连接。'}
        Write-Output '四电机版已初始化。5 号未安装，不参与启动判断。'
    }
    if ($relayBuild) {
        $relayOn=((Read-BenchWord $relayAddress) -band 0xFF00) -ne 0
        if ($relayOn) {Write-Output 'PA2 指令为高，未检测触点实况。'}
        else {Write-Output 'PA2 指令为低，双轮断电时缺少反馈属正常情况。'}
    }
    foreach ($n in 1,2) {
        if ($relayBuild -and !$relayOn) {continue}
        $id='0x20'+$n
        $dlc="DLC$n"; $fresh="Fresh$n"
        if ($r.$dlc -ne 8) {Write-Output "$n 号缺少 $id 完整反馈。请检查电调供电及 CAN 信号线。"}
        elseif ($r.$fresh -ne 1) {Write-Output "$n 号 $id 曾有数据，当前反馈超时或无效。"}
        else {Write-Output "$n 号 $id 反馈有效。"}
    }
    if ($r.CAN1Fault) {
        Write-Output 'CAN1 有故障锁存。'
        if ($brushBuild -or $fastBuild) {
            $lec=Read-BenchWord (0x200000C4 + $ioShift)
            $tries=Read-BenchWord (0x200000DC + $ioShift)
            $recovered=Read-BenchWord (0x200000E0 + $ioShift)
            Write-Output "CAN1 最近错误码 $lec，累计恢复尝试 $tries 次，成功 $recovered 次。"
            if ($lec -eq 5) {Write-Output '主控发送显性位时读回隐性位。请检查 CAN1 收发器供电、总线接线和终端。'}
        }
    }
    if ($brushBuild) {
        $edges=Read-BenchWord ($edgeBase + 0)
        $edgeTime=Read-BenchWord ($edgeBase + 4)
        $result=Read-BenchWord ($edgeBase + 8)
        $edgeFlags=Read-BenchWord ($edgeBase + 12)
        $edgeWheel=Read-BenchWord ($edgeBase + 16)
        $actions=@('尚无确认上拨','已接受启动','已发送零电流','CAN1 故障','电调反馈缺失','电机保护','尚未确认停稳','指令发送失败','仅请求继电器供电')
        if ($edges -ne (Read-BenchWord ($edgeBase + 0)) -or $result -ge $actions.Count -or (Read-BenchWord $tickAddress) -lt $r.Tick) {
            throw '上拨记录已变化或主控重启，请重新采样。'
        }
        Write-Output "累计确认上拨 $edges 次。最近一次结果为 $($actions[$result])。"
        if ($edges) {Write-Output "记录时刻 $edgeTime ms，CAN1 故障标志 $edgeFlags，双轮故障码 $edgeWheel。"}
    }
    if ($r.Switch -eq 0 -or $rows[0].DBUS -eq $r.DBUS) {Write-Output '遥控离线或档位未确认。关着遥控时这是预期结果。'}
    else {Write-Output "遥控有更新。左拨杆确认值为 $($r.Switch)，3 是中档，1 是上档，2 是下档。"}
    if ($relayBuild -and !$relayOn) {Write-Output '下次确认中档上拨仅供电。'}
    elseif ($r.Running) {Write-Output '双轮运行指令已生效，远离旋转部件。'}
    elseif ($r.Stopped) {Write-Output '双轮已确认停稳。启动需要新的中档到上档变化。'}
    else {Write-Output '双轮未确认停稳，启动条件未满足。'}
    if ($r.GroupFault) {
        $reasons=@('无','遥控掉线','总线异常','双轮保护','5 号故障','位置限位','正转超时','反转超时','恢复超时','发送失败')
        Write-Output "记录的组故障为 $($reasons[$r.GroupFault])。"
    }
    if ($r.WheelFault) {
        $reasons=@('无','反馈丢失','过热','过流','超速','堵转','转速偏差','启动超时','发送失败')
        Write-Output "记录的双轮故障为 $($reasons[$r.WheelFault])。"
    }
    Write-Output '以下是三次采样。Count 会回绕，Fresh 为 1 表示对应电机反馈有效。'
    $rows | Format-Table Tick,DBUS,Switch,Count1,Fresh1,Count2,Fresh2,Stopped,Running -AutoSize | Out-String -Width 125 | Write-Output
    if ($newBuild) {Show-WheelStartup}
} catch {
    Write-Output ("检查中止，未更改主控。"+$_.Exception.Message)
    exit 1
} finally {
    $client.Dispose()
}
