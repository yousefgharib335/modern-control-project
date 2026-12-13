[CmdletBinding()]
param(
    [ValidatePattern('^COM\d+$')]
    [string]$Port
)

$ErrorActionPreference = 'Stop'

function Receive-PwmLines {
    param($Serial, [IO.TextWriter]$Writer, [Text.StringBuilder]$Pending)

    [void]$Pending.Append($Serial.ReadExisting())
    $text = $Pending.ToString()
    $lastNewline = $text.LastIndexOf("`n")
    if ($lastNewline -lt 0) {
        return ''
    }

    $length = $lastNewline + 1
    $complete = $text.Substring(0, $length)
    [void]$Pending.Remove(0, $length)
    $Writer.Write($complete)
    return $complete
}

function Invoke-PwmCommand {
    param([string]$Text, $Serial, [IO.TextWriter]$Writer)

    $line = $Text.Trim()
    if ($line -eq 'Q') {
        return $false
    }
    if ($line -match '^M\s+(\d+)\s+(\d+(?:\.\d+)?)\s+(-?\d+(?:\.\d+)?)$') {
        $record = '# supply_measurement,{0},{1},{2}' -f $Matches[1], $Matches[2], $Matches[3]
        $Writer.WriteLine($record)
        [Console]::WriteLine($record)
    } elseif ($line -match '^NOTE\s+(.+)$') {
        $Writer.WriteLine('# note: ' + $Matches[1])
    } elseif ($line -match '^(?:[FR]\s+\d{1,3}|C\s+(?:\d+(?:\.\d+)?|\.\d+)|[SNZ])$') {
        $Serial.WriteLine($line)
        $Writer.WriteLine('# sent: ' + $line)
    } elseif ($line) {
        [Console]::WriteLine('Commands: F 20, R 20, C <counts/rev>, S, N, Z, M <trial> <volts> <amps>, NOTE <text>, Q')
    }
    return $true
}

if ([Console]::IsInputRedirected) {
    throw 'Open the recorder in an interactive Windows terminal.'
}

$ports = @([IO.Ports.SerialPort]::GetPortNames() | Sort-Object)
if ($ports.Count -eq 0) {
    throw 'No serial port found. Connect the Uno by USB and try again.'
}
if (-not $Port) {
    [Console]::WriteLine('Available ports: ' + ($ports -join ', '))
    [Console]::Write('Arduino port: ')
    $Port = [Console]::ReadLine().Trim()
}
if ($Port -notin $ports) {
    throw "Port $Port is unavailable. Use the COM port shown for your Uno in Arduino IDE."
}

$serial = [IO.Ports.SerialPort]::new($Port, 115200)
$serial.NewLine = "`n"
$serial.DtrEnable = $true
$serial.WriteTimeout = 500
$writer = $null
$path = $null
$ready = $false
$pending = [Text.StringBuilder]::new()
$entry = [Text.StringBuilder]::new()

try {
    $serial.Open()
    $logs = Join-Path $PSScriptRoot 'logs'
    [void][IO.Directory]::CreateDirectory($logs)
    $path = Join-Path $logs ('pwm-test-{0:yyyyMMdd-HHmmss-fff}.txt' -f (Get-Date))
    $file = [IO.File]::Open($path, [IO.FileMode]::CreateNew, [IO.FileAccess]::Write, [IO.FileShare]::Read)
    $writer = [IO.StreamWriter]::new($file, [Text.UTF8Encoding]::new($false))
    $writer.AutoFlush = $true
    $writer.WriteLine('# L298N PWM test recorded at {0:o} on {1}', (Get-Date), $Port)
    $writer.WriteLine('# supply_measurement,trial,supply_V,supply_current_A')
    [Console]::WriteLine("Logging to $path")
    [Console]::WriteLine('Waiting for the Arduino PWM sketch. Press Reset on the Uno if needed.')

    $startup = [Diagnostics.Stopwatch]::StartNew()
    while (-not $ready -and $startup.Elapsed.TotalSeconds -lt 8) {
        $lines = Receive-PwmLines $serial $writer $pending
        [Console]::Write($lines)
        $ready = $lines -match '(?m)^trial,direction,pwm_8bit,'
        Start-Sleep -Milliseconds 20
    }
    if (-not $ready) {
        throw 'No PWM sketch header received. Upload l298n_pwm_test.ino and close Arduino Serial Monitor before restarting.'
    }

    [Console]::WriteLine('Enter a trial command, M <trial> <volts> <amps>, NOTE <text>, or Q to save and exit.')
    $running = $true
    while ($running) {
        $lines = Receive-PwmLines $serial $writer $pending
        if ($lines) {
            if ($entry.Length -gt 0) { [Console]::WriteLine() }
            [Console]::Write($lines)
            if ($entry.Length -gt 0) { [Console]::Write($entry.ToString()) }
        }

        while ($running -and [Console]::KeyAvailable) {
            $key = [Console]::ReadKey($true)
            if ($key.Key -eq [ConsoleKey]::Enter) {
                [Console]::WriteLine()
                $running = Invoke-PwmCommand $entry.ToString() $serial $writer
                [void]$entry.Clear()
            } elseif ($key.Key -eq [ConsoleKey]::Backspace -and $entry.Length -gt 0) {
                [void]$entry.Remove($entry.Length - 1, 1)
                [Console]::Write("`b `b")
            } elseif (-not [char]::IsControl($key.KeyChar) -and $entry.Length -lt 160) {
                [void]$entry.Append($key.KeyChar)
                [Console]::Write($key.KeyChar)
            }
        }
        Start-Sleep -Milliseconds 20
    }
} finally {
    try {
        if ($serial.IsOpen -and $ready) {
            $serial.WriteLine('S')
            $writer.WriteLine('# sent: S (recorder closing)')
            Start-Sleep -Milliseconds 100
            [void](Receive-PwmLines $serial $writer $pending)
        }
    } catch {
        [Console]::Error.WriteLine('The recorder could not send the stop command or read its response.')
    } finally {
        $serial.Dispose()
        if ($writer) {
            if ($pending.Length -gt 0) { $writer.WriteLine($pending.ToString()) }
            $writer.Dispose()
        }
        if ($path) { [Console]::WriteLine("Saved $path") }
    }
}
