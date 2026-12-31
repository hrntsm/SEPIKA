# PowerShell 7。実行環境の設定を変更しないよう pwsh -File から呼び出す。
param([string] $Bindgen = "wasm-bindgen", [switch] $Pages)

$ErrorActionPreference = "Stop"
Set-Location (Join-Path $PSScriptRoot "../../..")
if (!$env:CARGO_TARGET_DIR) { $env:CARGO_TARGET_DIR = Join-Path (Get-Location) "target" }
$dist = Join-Path $env:CARGO_TARGET_DIR "sepika-web"
$target = "wasm32-unknown-unknown"
$env:CARGO_PROFILE_RELEASE_CODEGEN_UNITS = "16"
$env:CARGO_PROFILE_RELEASE_OPT_LEVEL = "s"
$env:CARGO_PROFILE_RELEASE_STRIP = "debuginfo"
$env:CARGO_PROFILE_RELEASE_PANIC = "abort"
$env:CARGO_PROFILE_RELEASE_LTO = "false"
$env:RUSTFLAGS = "-C link-arg=-zstack-size=8388608"
cargo build --locked --release -p sepika-desktop --target $target
if ($LASTEXITCODE) { exit $LASTEXITCODE }
& $Bindgen --remove-name-section --remove-producers-section --target web --out-dir $dist --out-name sepika (Join-Path $env:CARGO_TARGET_DIR "$target/release/sepika-desktop.wasm")
if ($LASTEXITCODE) { exit $LASTEXITCODE }

$assets = "index.html", "startup.js", "storage.js", "bridge.js", "worker.js"
$assets += "touch.js"
foreach ($name in $assets) { Copy-Item (Join-Path $PSScriptRoot $name) $dist }
Copy-Item "crates/sepika-pdf/fonts/OFL.txt" $dist
Copy-Item "LICENSE" (Join-Path $dist "LICENSE.txt")
Copy-Item "crates/sepika-math/LICENSE-LAPACK" (Join-Path $dist "LICENSE-LAPACK.txt")

# ローカル配信にも事前圧縮した WASM を使い、非対応環境向けに元のファイルを残す。
$wasmPath = Join-Path $dist "sepika_bg.wasm"
$inputStream = [IO.File]::OpenRead($wasmPath)
try {
    $outStream = [IO.File]::Create("$wasmPath.br")
    try {
        $br = [IO.Compression.BrotliStream]::new($outStream, [IO.Compression.CompressionLevel]::Optimal)
        try { $inputStream.CopyTo($br) } finally { $br.Dispose() }
    } finally { $outStream.Dispose() }
} finally { $inputStream.Dispose() }

# 画面と Worker が同じ版のときだけオフライン用の更新を有効にする。
$worker = Join-Path $PSScriptRoot "sw.js"
$integrity = [ordered]@{}
$files = $assets + @("sepika.js", "sepika_bg.wasm", "OFL.txt", "LICENSE.txt", "LICENSE-LAPACK.txt")
foreach ($asset in $files) {
    $url = if ($asset -eq "index.html") { "./" } else { "./$asset" }
    $hash = (Get-FileHash (Join-Path $dist $asset) -Algorithm SHA256).Hash
    $integrity[$url] = "sha256-" + [Convert]::ToBase64String([Convert]::FromHexString($hash))
}
$table = ConvertTo-Json -Compress $integrity
$script = (Get-Content -Raw $worker).Replace('"__FILES__"', $table)
$version = [Convert]::ToHexString([Security.Cryptography.SHA256]::HashData([Text.Encoding]::UTF8.GetBytes($script)))
$script.Replace("__VERSION__", $version) | Set-Content -Encoding utf8NoBOM (Join-Path $dist "sw.js")
if ($Pages) {
    # 公開先はローカル配信用の Brotli ファイルや開発用の型定義を含めない。
    $public = Join-Path $env:CARGO_TARGET_DIR "sepika-pages"
    New-Item -ItemType Directory -Force -Path $public | Out-Null
    foreach ($name in ($files + "sw.js")) { Copy-Item (Join-Path $dist $name) $public }
    $dist = $public
}
Write-Output "node `"$(Join-Path $PSScriptRoot 'serve.cjs')`" `"$dist`""
