# PowerShell 7。実行環境の設定を変更しないよう pwsh -File から呼び出す。
param([string] $Bindgen = "wasm-bindgen")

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

$assets = "index.html", "storage.js", "bridge.js", "worker.js"
foreach ($name in $assets) { Copy-Item (Join-Path $PSScriptRoot $name) $dist }
Copy-Item "crates/sepika-pdf/fonts/OFL.txt" $dist

# Worker と画面が同じ版を利用できるよう、配信内容の変更時だけキャッシュを切り替える。
$worker = Join-Path $PSScriptRoot "sw.js"
$hashes = foreach ($asset in ($assets + @("sepika.js", "sepika_bg.wasm", "OFL.txt"))) {
    (Get-FileHash (Join-Path $dist $asset)).Hash
}
$hashes += (Get-FileHash $worker).Hash
$version = [Convert]::ToHexString([Security.Cryptography.SHA256]::HashData([Text.Encoding]::UTF8.GetBytes(($hashes -join ""))))
(Get-Content -Raw $worker).Replace("__VERSION__", $version) | Set-Content -Encoding utf8NoBOM (Join-Path $dist "sw.js")
Write-Output "node `"$(Join-Path $PSScriptRoot 'serve.cjs')`" `"$dist`""
