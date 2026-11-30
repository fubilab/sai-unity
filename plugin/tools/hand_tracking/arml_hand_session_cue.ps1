# Starts arml_hand_session.sh on the ARML over SSH and speaks the pose protocol, synced to the first hand result.
# Usage: .\arml_hand_session_cue.ps1 <name> [-Env "SAI_HAND_PALM_THRESHOLD=40 ..."] [-Background white] [-CuesOn pc]
#   -Background  projected color during the run (projector_bg.sh on the ARML), recorded as background.txt
#   -CuesOn      arml (default): the cues play on the ARML speakers (WAVs rendered here once, played with paplay);
#                pc: spoken on this PC
#   -PlayerArgs  run the Unity player (arml_player_session.sh) with these arguments instead of the harness
param([Parameter(Mandatory)][string]$Name, [string]$Env = "", [int]$Seconds = 105, [string]$Background = "",
      [string]$PlayerArgs = "",
      [ValidateSet("arml", "pc")][string]$CuesOn = "arml",
      [string]$Target = "fubilab@192.168.137.150", [string]$Key = "$env:USERPROFILE\.ssh\arml_claude")
Add-Type -AssemblyName System.Speech
$ssh = @("-n", "-i", $Key, "-o", "BatchMode=yes", $Target)
$cues = [ordered]@{
    start = "Starting. Keep the device still, no hands."; none = "No hands."; right = "Right hand, open, move slowly."
    left = "Left hand."; both = "Both hands."; gestures = "Right hand gestures. Fist, peace, pinch, thumbs up."
    done = "Done. Hands down."; failed = "The camera did not start."
}
$voice = New-Object System.Speech.Synthesis.SpeechSynthesizer
$voice.Rate = 1
if ($CuesOn -eq "arml") {
    # Render the cues once and copy them to ~/handtune/cues on the ARML
    $have = & ssh @ssh "ls ~/handtune/cues 2>/dev/null | wc -l"
    if ([int]$have -lt $cues.Count) {
        $dir = Join-Path $env:TEMP "arml_cues"; New-Item -ItemType Directory -Force $dir | Out-Null
        foreach ($k in $cues.Keys) {
            $voice.SetOutputToWaveFile((Join-Path $dir "$k.wav")); $voice.Speak($cues[$k])
        }
        $voice.SetOutputToDefaultAudioDevice()
        & ssh @ssh "mkdir -p ~/handtune/cues"
        & scp -i $Key -o BatchMode=yes (Get-ChildItem $dir -Filter *.wav | % FullName) "${Target}:handtune/cues/"
    }
}
function Say([string]$k) {
    if ($CuesOn -eq "arml") {
        Start-Process ssh -NoNewWindow -ArgumentList (@("-n", "-i", "`"$Key`"", "-o", "BatchMode=yes", $Target,
            "`"XDG_RUNTIME_DIR=/run/user/`$(id -u) paplay ~/handtune/cues/$k.wav`"")) | Out-Null
    } else {
        $voice.SpeakAsync($cues[$k]) | Out-Null
    }
}
$log = "~/handtune/results/$Name/hands.jsonl"
& ssh @ssh "rm -rf ~/handtune/results/$Name"
if ($Background) {
    # projected background color for the whole run, give the window a moment to go full screen
    & ssh @ssh "~/handtune/tools/projector_bg.sh $Background"
    Start-Sleep -Seconds 2
}
# The run is its own ssh process (in the foreground on the ARML), the cues poll its log separately
$runCommand = if ($PlayerArgs) { "tools/arml_player_session.sh $Name 95 $PlayerArgs" } else { "tools/arml_hand_session.sh $Name $Seconds" }
$run = Start-Process ssh -NoNewWindow -PassThru -ArgumentList (@("-n", "-i", "`"$Key`"", "-o", "BatchMode=yes", $Target,
    "`"cd ~/handtune && $Env $runCommand > results/$Name.console 2>&1`""))
Say "start"
$deadline = (Get-Date).AddSeconds(60)
while ((& ssh @ssh "test -s $log && echo y") -ne "y") {
    if ((Get-Date) -gt $deadline) { Say "failed"; exit 1 }
    Start-Sleep -Milliseconds 300
}
$start = Get-Date
foreach ($c in @(@(0, "none"), @(10, "right"), @(30, "left"), @(50, "both"), @(70, "gestures"), @(90, "done"))) {
    while (((Get-Date) - $start).TotalSeconds -lt $c[0]) { Start-Sleep -Milliseconds 100 }
    Write-Host ("{0,3} s  {1}" -f $c[0], $cues[$c[1]])
    Say $c[1]
}
$run.WaitForExit()
if ($Background) {
    & ssh @ssh "echo $Background > ~/handtune/results/$Name/background.txt; ~/handtune/tools/projector_bg.sh off"
}
Write-Host "run finished"
