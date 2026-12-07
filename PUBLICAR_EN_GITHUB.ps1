$ErrorActionPreference = 'Stop'

if (-not (Get-Command git -ErrorAction SilentlyContinue)) {
    throw 'Git no está instalado o no está disponible en PATH. Instala Git for Windows y vuelve a ejecutar.'
}

Set-Location $PSScriptRoot

if (-not (Test-Path '.git')) {
    git init -b main
}

git add .
git status

$name = git config user.name
$email = git config user.email
if (-not $name -or -not $email) {
    Write-Host 'Configura tu identidad de Git antes de continuar:' -ForegroundColor Yellow
    Write-Host 'git config --global user.name "Tu nombre"'
    Write-Host 'git config --global user.email "tu-correo"'
    throw 'Falta la identidad local de Git.'
}

$hasCommit = $true
git rev-parse --verify HEAD *> $null
if ($LASTEXITCODE -ne 0) { $hasCommit = $false }
if (-not $hasCommit) {
    git commit -m 'Initial VEHICLE TELEMETRY V5'
} else {
    git commit -m 'Update VEHICLE TELEMETRY documentation and evidence'
}

$remotes = git remote
if ($remotes -notcontains 'origin') {
    $remote = Read-Host 'Pega la URL HTTPS del repositorio vacío de GitHub'
    if ([string]::IsNullOrWhiteSpace($remote)) { throw 'No se proporcionó una URL remota.' }
    git remote add origin $remote
}

git push -u origin main
Write-Host 'Publicación completada. Verifica el enlace en una ventana privada.' -ForegroundColor Green
