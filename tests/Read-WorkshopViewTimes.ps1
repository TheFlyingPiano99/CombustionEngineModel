# Summarize an existing -Trace comparison without launching the simulator.
param([Parameter(Mandatory)][string]$Base)
$ErrorActionPreference='Stop'
$rows=@(Get-Content "$Base.csv" | Where-Object { $_ -match '^baseline,' } | ConvertFrom-Csv)
$log=Get-Content "$Base.err"
$samples=@{}
foreach($kind in 'scene','vulkan','gpu','exposure') {
    $samples[$kind]=@{}
    foreach($line in ($log -match "^\[$kind-ms\] ")) {
        $fields=$line.Split(' ')
        $samples[$kind][[int]$fields[1]]=$fields
    }
}
$uploads=@($log -match '^\[stream-ms\] ')
$panels=@($log -match '^\[panel-refresh\] ')
$offset=0.
foreach($line in ($log -match '^\[comparison-start\] ')) { $offset=[double]$line.Split(' ')[1] }
foreach($begin in 4,28) {
    $start=$offset+$begin
    $totals=[ordered]@{
        Frame=0.;Build=0.;Setup=0.;Roads=0.;Machinery=0.;Effects=0.;PanelsAndCopy=0.
        RecordAndUpload=0.;GPU=0.;Rotor=0.;VertexMB=0.
    }
    $count=0
    # Row zero precedes the first draw. Row i reports the elapsed time
    # for submission i. The GPU counters arrive after the next fence.
    for($i=1;$i -lt $rows.Count;++$i) {
        $t=[double]$rows[$i].wall_s
        if($t -lt $start -or $t -ge $start+15) {continue}
        $scene=$samples.scene[$i]
        $cpu=$samples.vulkan[$i]
        $gpu=$samples.gpu[$i]
        $exposure=$samples.exposure[$i]
        if(!$scene -or !$cpu -or !$gpu -or !$exposure -or $i -gt $uploads.Count) {
            throw "Incomplete frame trace at submission $i"
        }
        $upload=$uploads[$i-1].Split(' ')
        $totals.Frame+=[double]$rows[$i].frame_ms
        $totals.Build+=[double]$cpu[2]
        $totals.Setup+=[double]$scene[3]
        $totals.Roads+=[double]$scene[5]
        $totals.Machinery+=[double]$scene[6]
        $totals.Effects+=[double]$scene[11]
        $totals.PanelsAndCopy+=[double]$upload[1]
        $totals.RecordAndUpload+=[double]$cpu[7]
        foreach($k in 2..7) { $totals.GPU+=[double]$gpu[$k] }
        $totals.Rotor+=[double]$exposure[4]
        $totals.VertexMB+=[double]$upload[2]/1000000
        ++$count
    }
    if (!$count) {throw "Empty measurement at $start seconds"}
    foreach($key in @($totals.Keys)) { $totals[$key]=[Math]::Round($totals[$key]/$count,2) }
    # Panel traffic is reported in blocks of 120 submissions. Exclude
    # partial blocks and any that cross the camera transition.
    $panelFrames=0
    $copied=0L
    $available=0L
    for($i=0;$i -lt $panels.Count;++$i) {
        $end=($i+1)*120
        if($end -ge $rows.Count -or [double]$rows[$end-120].wall_s -lt $start -or
           [double]$rows[$end].wall_s -ge $start+15) {continue}
        $fields=$panels[$i].Split(' ')
        $copied+=[long]$fields[4]
        $available+=[long]$fields[5]
        $panelFrames+=120
    }
    if ($panelFrames) {
        $totals.PanelFrames=$panelFrames
        $totals.PanelUploadMB=[Math]::Round($copied/$panelFrames/1e6,3)
        $totals.PanelTotalMB=[Math]::Round($available/$panelFrames/1e6,3)
    }
    $totals.View=if ($begin -eq 4) {'workshop'} else {'outside'}
    [pscustomobject]$totals
}
