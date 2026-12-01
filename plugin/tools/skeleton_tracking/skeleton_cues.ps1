# Spoken movement cues for a skeleton recording (Windows speech, this PC's speakers).
# Usage: skeleton_cues.ps1 [-Log path]   writes "wall_clock_seconds<TAB>cue" lines (same clock as SAI_SKELETON_LOG "wall")
param([string]$Log = "")
Add-Type -AssemblyName System.Speech
$voice = New-Object System.Speech.Synthesis.SpeechSynthesizer
$voice.Rate = 0
# seconds after "go", cue
$cues = @(
    @(0, "Stand still, arms down"),
    @(5, "Raise your right arm"),
    @(10, "Arm down"),
    @(14, "Raise your left arm"),
    @(19, "Arm down"),
    @(23, "Both arms up"),
    @(28, "Arms down"),
    @(32, "March. Lift your knees, one after the other"),
    @(42, "Stop. Stand still"),
    @(45, "Done")
)
function Get-WallSeconds { [DateTimeOffset]::UtcNow.ToUnixTimeMilliseconds() / 1000.0 }
$voice.Speak("Starting in 3, 2, 1")
$go = Get-WallSeconds
foreach ($cue in $cues) {
    $wait = $go + $cue[0] - (Get-WallSeconds)
    if ($wait -gt 0) { Start-Sleep -Milliseconds ([int]($wait * 1000)) }
    $line = "{0:F3}`t{1}" -f (Get-WallSeconds), $cue[1]
    if ($Log) { Add-Content -Path $Log -Value $line }
    Write-Output $line
    $voice.SpeakAsync($cue[1]) | Out-Null
}
Start-Sleep -Seconds 2
