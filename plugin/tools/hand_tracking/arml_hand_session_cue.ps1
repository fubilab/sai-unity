# Starts arml_hand_session.sh on the ARML over SSH and speaks the pose protocol on this PC,
# synced to the first hand result. Usage: .\arml_hand_session_cue.ps1 <name> [-Env "SAI_HAND_PALM_THRESHOLD=40 ..."]
param([Parameter(Mandatory)][string]$Name, [string]$Env = "", [int]$Seconds = 105,
      [string]$Target = "fubilab@192.168.137.150", [string]$Key = "$env:USERPROFILE\.ssh\arml_claude")
Add-Type -AssemblyName System.Speech
$voice = New-Object System.Speech.Synthesis.SpeechSynthesizer
$voice.Rate = 1
$ssh = @("-n", "-i", $Key, "-o", "BatchMode=yes", $Target)
$log = "~/handtune/results/$Name/hands.jsonl"
# The run is its own ssh process (in the foreground on the ARML), the cues poll its log separately
& ssh @ssh "rm -rf ~/handtune/results/$Name"
$run = Start-Process ssh -NoNewWindow -PassThru -ArgumentList (@("-n", "-i", "`"$Key`"", "-o", "BatchMode=yes", $Target,
    "`"cd ~/handtune && $Env tools/arml_hand_session.sh $Name $Seconds > results/$Name.console 2>&1`""))
$voice.Speak("Starting $Name. Keep the device still, no hands.")
$deadline = (Get-Date).AddSeconds(60)
while ((& ssh @ssh "test -s $log && echo y") -ne "y") {
    if ((Get-Date) -gt $deadline) { $voice.Speak("The camera did not start."); exit 1 }
    Start-Sleep -Milliseconds 300
}
$start = Get-Date
$cues = @(@(0, "No hands."), @(10, "Right hand, open, move slowly."), @(30, "Left hand."), @(50, "Both hands."),
          @(70, "Right hand gestures. Fist, peace, pinch, thumbs up."), @(90, "Done. Hands down."))
foreach ($c in $cues) {
    while (((Get-Date) - $start).TotalSeconds -lt $c[0]) { Start-Sleep -Milliseconds 100 }
    Write-Host ("{0,3} s  {1}" -f $c[0], $c[1])
    $voice.SpeakAsync($c[1]) | Out-Null
}
$run.WaitForExit()
Write-Host "run finished"
