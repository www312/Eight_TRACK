# Run in PowerShell:  cd "c:\Users\PC\Desktop\STM32demo\Eight_TRACK"
#                      .\git-init-and-push.ps1
# Optional: .\git-init-and-push.ps1 -RemoteUrl "https://github.com/YOUR_USER/Eight_TRACK.git"

param(
    [string]$RemoteUrl = ""
)

$ErrorActionPreference = "Stop"
Set-Location $PSScriptRoot

if (-not (Test-Path .git)) {
    git init
    Write-Host "Initialized git repository."
}

git add -A
$staged = (git diff --cached --name-only | Measure-Object -Line).Lines
Write-Host "Staged files: $staged"

$status = git status --porcelain
if ($status) {
    git commit -m "Initial commit: Eight_TRACK line following project"
    Write-Host "Commit done:"
    git log -1 --oneline
} else {
    Write-Host "Nothing to commit (clean or already committed)."
}

if ($RemoteUrl) {
    $remotes = git remote
    if ($remotes -notcontains "origin") {
        git remote add origin $RemoteUrl
    } else {
        Write-Host "Remote 'origin' already exists. Skipping add."
    }
    $branch = git branch --show-current
    if (-not $branch) { git checkout -b main; $branch = "main" }
    git push -u origin $branch
    Write-Host "Pushed to $RemoteUrl"
} else {
    Write-Host ""
    Write-Host "No -RemoteUrl given. Local repo only."
    Write-Host "Create a repo on GitHub, then run:"
    Write-Host "  git remote add origin https://github.com/YOUR_USER/Eight_TRACK.git"
    Write-Host "  git branch -M main"
    Write-Host "  git push -u origin main"
}
