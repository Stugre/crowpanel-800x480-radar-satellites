param(
    [string]$SdRoot = "J:\"
)

$ErrorActionPreference = "Stop"
Add-Type -AssemblyName System.Drawing

$root = (Resolve-Path $SdRoot).Path
$catalog = Join-Path $root "radar\catalog"
$logoSource = Join-Path $catalog "logos\icao"
$flagSource = Join-Path $catalog "flags"
$logoTarget = Join-Path $catalog "logos\ui\icao"
$flagTarget = Join-Path $catalog "flags\ui"

New-Item -ItemType Directory -Force -Path $logoTarget | Out-Null
New-Item -ItemType Directory -Force -Path $flagTarget | Out-Null

function New-UiPng {
    param(
        [Parameter(Mandatory=$true)][string]$Source,
        [Parameter(Mandatory=$true)][string]$Destination,
        [Parameter(Mandatory=$true)][int]$Width,
        [Parameter(Mandatory=$true)][int]$Height,
        [Parameter(Mandatory=$true)][string]$Background,
        [Parameter(Mandatory=$true)][int]$Padding
    )

    $src = [System.Drawing.Image]::FromFile($Source)
    try {
        $dst = New-Object System.Drawing.Bitmap $Width, $Height, ([System.Drawing.Imaging.PixelFormat]::Format32bppArgb)
        try {
            $graphics = [System.Drawing.Graphics]::FromImage($dst)
            try {
                $graphics.CompositingQuality = [System.Drawing.Drawing2D.CompositingQuality]::HighQuality
                $graphics.InterpolationMode = [System.Drawing.Drawing2D.InterpolationMode]::HighQualityBicubic
                $graphics.SmoothingMode = [System.Drawing.Drawing2D.SmoothingMode]::HighQuality
                $graphics.PixelOffsetMode = [System.Drawing.Drawing2D.PixelOffsetMode]::HighQuality
                $graphics.Clear([System.Drawing.ColorTranslator]::FromHtml($Background))

                $maxW = [Math]::Max(1, $Width - ($Padding * 2))
                $maxH = [Math]::Max(1, $Height - ($Padding * 2))
                $scale = [Math]::Min($maxW / $src.Width, $maxH / $src.Height)
                $drawW = [Math]::Max(1, [int][Math]::Round($src.Width * $scale))
                $drawH = [Math]::Max(1, [int][Math]::Round($src.Height * $scale))
                $x = [int][Math]::Round(($Width - $drawW) / 2)
                $y = [int][Math]::Round(($Height - $drawH) / 2)
                $graphics.DrawImage($src, $x, $y, $drawW, $drawH)
            }
            finally {
                $graphics.Dispose()
            }

            $dst.Save($Destination, [System.Drawing.Imaging.ImageFormat]::Png)
        }
        finally {
            $dst.Dispose()
        }
    }
    finally {
        $src.Dispose()
    }
}

$logoCount = 0
Get-ChildItem -Path $logoSource -Filter *.png -File | ForEach-Object {
    $out = Join-Path $logoTarget $_.Name
    New-UiPng -Source $_.FullName -Destination $out -Width 72 -Height 34 -Background "#07111A" -Padding 3
    $logoCount++
}

$flagCount = 0
Get-ChildItem -Path $flagSource -Filter *.png -File | ForEach-Object {
    $out = Join-Path $flagTarget $_.Name
    New-UiPng -Source $_.FullName -Destination $out -Width 28 -Height 20 -Background "#07111A" -Padding 1
    $flagCount++
}

Write-Host "UI logos prepared: $logoCount"
Write-Host "UI flags prepared: $flagCount"
Write-Host "Output: $catalog"
