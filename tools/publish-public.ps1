# Publishes the current commit of this private repo as one "Public snapshot"
# commit on the public repo (remote "public", branch main).
#
# Why a script: the public repo only gets snapshots, not the private history.
# An earlier snapshot pushed the LFS pointers without the LFS files, so every
# model, STL, PDF and video on the public repo was an empty pointer. This
# script uploads the LFS files explicitly before it pushes the commit.
#
# Usage, from the repo root:  .\tools\publish-public.ps1
# It publishes HEAD as committed; uncommitted changes are never included.

$ErrorActionPreference = 'Stop'

function Invoke-Git {
    $out = & git @args
    if ($LASTEXITCODE -ne 0) { throw "git $($args -join ' ') failed" }
    $out
}

Invoke-Git fetch public | Out-Null

$tree = Invoke-Git rev-parse 'HEAD^{tree}'
$publicTree = Invoke-Git rev-parse 'public/main^{tree}'
if ($tree -eq $publicTree) {
    Write-Host 'Public repo already matches HEAD. Nothing to publish.'
    exit 0
}

# Parent on public/main keeps the public history linear: no force push needed.
$stamp = Get-Date -Format 'yyyy-MM-dd HH:mm:ss'
$commit = Invoke-Git commit-tree $tree -p public/main -m "Public snapshot ($stamp)"

$oids = Invoke-Git lfs ls-files --long $commit | ForEach-Object { ($_ -split ' ')[0] } | Sort-Object -Unique
if ($oids) {
    Write-Host "Uploading $(@($oids).Count) LFS files to public..."
    Invoke-Git lfs push --object-id public @oids
}

Invoke-Git push public "${commit}:refs/heads/main"
Write-Host "Published $commit to public/main."
