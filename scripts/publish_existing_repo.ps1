# Publica el proyecto inicial EN EL REPOSITORIO YA CREADO de Wolfstein11.
$ErrorActionPreference = 'Stop'
$owner = 'Wolfstein11'
$repo = 'skidsteer-traversability-thesis'
$full = "$owner/$repo"
$source = (Resolve-Path (Join-Path $PSScriptRoot '..')).Path

foreach ($cmd in @('gh', 'git')) {
    if (-not (Get-Command $cmd -ErrorAction SilentlyContinue)) {
        throw "No se encuentra '$cmd'. Instala Git y GitHub CLI."
    }
}
$current = ((gh api user --jq '.login') | Out-String).Trim()
if ($LASTEXITCODE -ne 0 -or $current -cne $owner) {
    throw "GitHub CLI debe estar autenticado como '$owner'. Cuenta actual: '$current'. Ejecuta gh auth login."
}
$null = gh repo view $full --json name --jq .name
if ($LASTEXITCODE -ne 0) { throw "No se puede acceder al repositorio $full" }

$working = Join-Path ([System.IO.Path]::GetTempPath()) ("skidsteer-upload-" + [Guid]::NewGuid().ToString('N'))
New-Item -ItemType Directory -Path $working | Out-Null
try {
    gh repo clone $full $working
    if ($LASTEXITCODE -ne 0) { throw 'Falló la clonación del repositorio' }
    $existing = @(git -C $working ls-files)
    if ($LASTEXITCODE -ne 0) { throw 'No se pudo comprobar el contenido existente' }
    $unexpected = @($existing | Where-Object { $_ -ne 'README.md' })
    if ($unexpected.Count -gt 0) {
        throw "El repositorio ya contiene archivos además de README.md. Revisa los cambios manualmente para evitar sobrescribirlos."
    }
    foreach ($item in @('.github','.gitignore','config','docs','ros2_ws','scripts','src','tests','README.md')) {
        Copy-Item -LiteralPath (Join-Path $source $item) -Destination $working -Recurse -Force
    }
    git -C $working add -A
    if ($LASTEXITCODE -ne 0) { throw 'git add falló' }
    $changes = git -C $working status --porcelain
    if (-not $changes) { Write-Host 'No hay cambios por publicar.'; return }
    git -C $working commit -m 'chore: add thesis research scaffold and dependency manifests'
    if ($LASTEXITCODE -ne 0) { throw 'git commit falló. Configura user.name y user.email.' }
    git -C $working push origin HEAD:main
    if ($LASTEXITCODE -ne 0) { throw 'git push falló. Comprueba los permisos y la autenticación.' }
    Write-Host "Publicado: https://github.com/$full"
}
finally {
    if (Test-Path -LiteralPath $working) { Remove-Item -LiteralPath $working -Recurse -Force }
}
