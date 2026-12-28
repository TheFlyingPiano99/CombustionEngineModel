# From the repository root in PowerShell 7 after building engine_replay_tests in Release.
param([switch]$Instrument,[switch]$Scalar,[switch]$Float,[switch]$Interactive,[switch]$CompareFull,[switch]$Alternate,
      [string]$Build='build',[switch]$FixedLive,[ValidateSet(200,250,400)][int]$FixedTickUs=200)
$ErrorActionPreference = 'Stop'
if ($FixedLive -and (!$CompareFull -or !$Interactive)) { throw 'Use -FixedLive with -Interactive -CompareFull' }
if (!$FixedLive -and $PSBoundParameters.ContainsKey('FixedTickUs')) {throw 'Use -FixedTickUs with -FixedLive'}
if ($CompareFull -and !$Interactive) { throw 'Use -Interactive for the free V12 comparison' }
if ($Alternate -and !$Interactive) { throw 'The alternate flight stages require -Interactive' }
if (!(Get-Command cl.exe -ErrorAction SilentlyContinue)) {
    $locator = Join-Path ${env:ProgramFiles(x86)} 'Microsoft Visual Studio/Installer/vswhere.exe'
    $vs = & $locator -latest -products '*' -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath
    & "$vs/Common7/Tools/Launch-VsDevShell.ps1" -Arch amd64 -HostArch amd64 -SkipAutomaticLocation | Out-Null
}
$name = if ($Scalar) { "$Build/engine-scalar" } else { "$Build/engine-batch" }
$source = 'tests/engine_cost.cpp'
if ($Interactive) {
    $Float = $true
    $source = 'tests/interactive_cost.cpp'
    $name += '-interactive'
}
if ($Float) { $name += '-float' }
if ($FixedLive) { $name += '-fixed-live' }
if ($FixedTickUs -ne 200) { $name += "-$FixedTickUs" }
$flags = @()
if ($Instrument) {
    $name += '-phases'
    # Never compile phase probes into the app. Fail if a marker moves or becomes ambiguous.
    $include = "$name-include"
    function Add-PhaseProbe([string]$File, [hashtable]$Markers) {
        $text = (Get-Content -LiteralPath "src/$File" -Raw).Replace("`r`n","`n")
        foreach ($index in $Markers.Keys) {
            $line = $Markers[$index]
            if ([regex]::Matches($text,[regex]::Escape($line)).Count -ne 1) {
                throw "Check phase $index in $File"
            }
            $phase = "$index" -replace '[a-z]+$',''
            $text = $text.Replace($line, "::meter.enter($phase); $line")
        }
        New-Item -ItemType Directory -Force -Path (Split-Path "$include/$File") | Out-Null
        Set-Content -LiteralPath "$include/$File" -Value $text -Encoding utf8NoBOM
    }
    Add-PhaseProbe 'engine/fired_cycle.hpp' @{
        1 = "for (const auto& [id,sign] : boundaries)`n            totals.boundary.add"
        2 = "auto& gas = network.gas;`n        const T mid"
    }
    Add-PhaseProbe 'gas/exchange_network.hpp' @{
        3 = 'T dt = duration-elapsed;'
        4 = 'for (auto& n : nodes) { n.outgoing'
        5 = 'if (!(elapsed+dt > elapsed))'
        6 = 'const auto wave ='
        7 = "for (auto& n : nodes) {`n                if (n.fixed) continue;"
    }
    if ($Interactive) {
        Add-PhaseProbe 'engine/timed_shaft.hpp' @{
            8 = 'prop->calculateLoads'
            1 = "if (automatic) {`n                    // Same-time"
            9 = 'const auto work = active.holdSpeed'
            '8a' = 'if (prop) prop->advance'
            '1a' = 'out.crank_Nms +='
            10 = "shaft.finishElectrical();`n        return result;"
        }
        Add-PhaseProbe 'engine/shaft_cycle.hpp' @{
            10 = 'const bool running = gas.multirate'
            9 = 'const auto start = state();'
            '9a' = 'const double travel = gas.angle()-angle;'
            '10a' = 'dissipate(w,distance,dt'
            11 = 'if (gas.history && omega > 0 && !nearStop)'
        }
    }
    $flags = '/DPROFILE_ENGINE_PHASES',"/I$include"
}
if ($Alternate) {
    $name += '-alternate'
    $flags += '/DALTERNATE_FLIGHT_STAGES'
}
if (!$Scalar) { $flags += '/DCYCLE_AVX_RECOVERY' }
if ($Float) { $flags += '/DENGINE_COST_FLOAT' }
cl.exe /nologo /std:c++latest /MD /O2 /Ob2 /DNDEBUG /EHsc @flags /Isrc "/Fo:$name.obj" "/Fe:$name.exe" $source "$Build/Release/engine_document.lib" "$Build/Release/engine_audio.lib" "$Build/Release/engine_xml.lib" comdlg32.lib ole32.lib shell32.lib winmm.lib
if ($LASTEXITCODE) { throw 'Could not build engine cost probe' }
$mode=@()
if ($FixedLive) { $mode=@(if ($FixedTickUs -eq 200) { '--fixed-live' } else { "--fixed-$FixedTickUs" }) }
& "$name.exe" engines "$name-trace.csv" @mode | Tee-Object -FilePath "$name.csv"
if ($LASTEXITCODE) { throw 'Engine cost probe failed' }
if ($CompareFull) {
    & "$name.exe" engines "$name-full-trace.csv" --full | Tee-Object -FilePath "$name-full.csv"
    if ($LASTEXITCODE) { throw 'Full V12 reference failed' }
    $a=Import-Csv "$name-trace.csv"
    $b=Import-Csv "$name-full-trace.csv"
    if ($a.Count -ne 3750 -or $b.Count -ne $a.Count) { throw 'Incomplete worker trace' }
    $rpm=$charge=$volts=$speedError=$pressure=$referencePressure=0.0
    $debt=$peakDebt=0.0
    for ($i=0; $i -lt $a.Count; ++$i) {
        foreach ($sample in $a[$i],$b[$i]) {
            foreach ($field in 'rpm','fuel_kg','work_J','thrust_Ns','battery','volts','replay_us','pressure_kPa','cost_us') {
                if ([string]::IsNullOrWhiteSpace($sample.$field) -or ![double]::IsFinite([double]$sample.$field)) {
                    throw "Missing or non-finite $field at $i"
                }
            }
            if ([double]$sample.cost_us -le 0) { throw "Invalid timing at $i" }
        }
        # A serial worker can recover earlier delays but cannot bank spare time.
        $debt=[Math]::Max(0.0,$debt+[double]$a[$i].cost_us-2000.0)
        $peakDebt=[Math]::Max($peakDebt,$debt)
        if ([int]$a[$i].ms -ne 2*($i+1) -or $a[$i].ms -ne $b[$i].ms -or
            [int]$b[$i].cells -ne 180 -or [int]$b[$i].tick_us -ne 20 -or [int]$b[$i].replay_us -ne 0) {
            throw "Invalid reference or time grid at $i"
        }
        if ($FixedLive -and ([int]$a[$i].tick_us -ne $FixedTickUs -or [int]$a[$i].cells -ne 48 -or [int]$a[$i].replay_us -ne 0)) {
            throw "Unexpected fixed profile at $i"
        }
        $pressure+=[double]$a[$i].pressure_kPa
        $referencePressure+=[double]$b[$i].pressure_kPa
        $speedError=[Math]::Max($speedError,[Math]::Abs([double]$a[$i].rpm/[double]$b[$i].rpm-1))
        $rpm=[Math]::Max([double]$rpm,[Math]::Abs([double]$a[$i].rpm-[double]$b[$i].rpm))
        $charge=[Math]::Max([double]$charge,[Math]::Abs([double]$a[$i].battery-[double]$b[$i].battery))
        $volts=[Math]::Max([double]$volts,[Math]::Abs([double]$a[$i].volts-[double]$b[$i].volts))
    }
    $result=[pscustomobject]@{
        WorkChange_pct = 100*([double]$a[-1].work_J/[double]$b[-1].work_J-1)
        FuelChange_pct = 100*([double]$a[-1].fuel_kg/[double]$b[-1].fuel_kg-1)
        ThrustChange_pct = 100*([double]$a[-1].thrust_Ns/[double]$b[-1].thrust_Ns-1)
        MaxRPM = $rpm
        MaxSpeedError_pct = 100*$speedError
        MeanPressureChange_pct = 100*($pressure/$referencePressure-1)
        MissedIntervals = @($a | Where-Object {[double]$_.cost_us -gt 2000}).Count
        MeanCost_us = ($a | Measure-Object cost_us -Average).Average
        EstimatedPeakBacklog_ms = $peakDebt/1000
        EstimatedFinalBacklog_ms = $debt/1000
        MaxChargeFraction = $charge
        MaxBus_V = $volts
    }
    $result | ConvertTo-Csv | Tee-Object -FilePath "$name-comparison.csv"
    if ($FixedLive) {
        foreach($key in 'WorkChange_pct','FuelChange_pct','ThrustChange_pct','MaxSpeedError_pct','MeanPressureChange_pct') {
            $bound=if ($key -eq 'MeanPressureChange_pct') {5} else {1}
            if (![double]::IsFinite($result.$key) -or [Math]::Abs($result.$key) -gt $bound) {
                throw "Fixed V12 exceeded the $key limit"
            }
        }
        if (!($result.MeanCost_us -gt 0 -and $result.MeanCost_us -le 2000)) {throw 'Fixed V12 exceeded the mean interval budget'}
        if ($debt -gt 2000) { throw 'Fixed V12 finished more than one exchange behind' }
    }
}
