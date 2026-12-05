$cbDrv = "C:\Users\mssub\.gemini\antigravity\brain\1624cbb5-bbe1-4e34-a8a3-c4b98e052361\scratch\codebndr\windows-drivers-installer-master\drivers"
$logFile = "c:\Users\mssub\Desktop\ESP32CANmeter\arduino_rev_lamp\ftdi_fix.log"

"Installing FTDI 2.08.30 WHQL driver..." | Out-File $logFile -Encoding utf8
pnputil /add-driver "$cbDrv\ftdibus\ftdibus.inf" /install | Out-File $logFile -Append -Encoding utf8
pnputil /add-driver "$cbDrv\ftdiport\ftdiport.inf" /install | Out-File $logFile -Append -Encoding utf8
Start-Sleep -Seconds 2
$ports = [System.IO.Ports.SerialPort]::getportnames()
"Detected ports after install: $($ports -join ', ')" | Out-File $logFile -Append -Encoding utf8
"Done." | Out-File $logFile -Append -Encoding utf8
