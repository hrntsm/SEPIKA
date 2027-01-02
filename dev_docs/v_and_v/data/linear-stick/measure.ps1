$ErrorActionPreference='Stop'
$env:RAYON_NUM_THREADS='1'
Set-Location -LiteralPath $PSScriptRoot
foreach($pair in @('before1','after1','after2','before2')) {
    $id=$pair.Substring(0,$pair.Length-1)
    $kinds=if($id -eq 'after'){'0,1,3,5'}else{'0,1'}
    & ".\$id.exe" "$pair.csv" 5 $kinds > "$pair.log"
    if($LASTEXITCODE -ne 0){throw $pair}
    Write-Output "$pair 完了"
}
$summary=foreach($model in @('before','after')){
    foreach($run in 1,2){
        Import-Csv "$model$run.csv"|Where-Object {[int]$_.repeat -gt 0}|ForEach-Object {
            [pscustomobject]@{
                version=$model;round=([int]$_.repeat+4*($run-1));stories=$_.stories;kind=$_.kind;T1_s=$_.T1_s
                generation_ms=$_.gen_ms;analysis_ms=$_.solve_ms;total_ms=$_.total_ms
            }
        }
    }
}
$summary|Export-Csv 'timings.csv' -NoTypeInformation -Encoding utf8
$peaks=foreach($model in @('before','after')){
    Import-Csv "$($model)1.csv"|Where-Object {$_.repeat -eq '1'} | ForEach-Object {
        $q=$_.Q_kN.Split('|')
        $r=$_.R_rad.Split('|')
        $a=$_.A_Gal.Split('|')
        for($i=0;$i -lt [int]$_.stories;$i++){
            [pscustomobject]@{version=$model;stories=$_.stories;kind=$_.kind;floor=$i+1;Q_kN=$q[$i];R_rad=$r[$i];A_Gal=$a[$i]}
        }
    }
}
$peaks | Export-Csv 'peaks.csv' -NoTypeInformation -Encoding utf8
