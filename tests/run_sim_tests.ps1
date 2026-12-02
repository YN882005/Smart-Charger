param(
	[Parameter(Mandatory = $true)][string]$Gdb,
	[Parameter(Mandatory = $true)][string]$Elf
)

$output = & $Gdb -batch `
	-ex "target sim" `
	-ex "load" `
	-ex "run" `
	-ex "print (int)*(unsigned short*)&s_passed_tests" `
	-ex "print (int)*(unsigned short*)&s_failed_tests" `
	$Elf 2>&1
$gdbExitCode = $LASTEXITCODE
$output | ForEach-Object { Write-Output $_ }

$counts = [regex]::Matches(($output -join "`n"), '\$\d+\s*=\s*(\d+)')
if ($gdbExitCode -ne 0 -or $counts.Count -lt 2) {
	Write-Error "AVR simulator did not report test results."
	exit 1
}

$passed = [int]$counts[$counts.Count - 2].Groups[1].Value
$failed = [int]$counts[$counts.Count - 1].Groups[1].Value
if ($failed -ne 0) {
	Write-Error "Firmware tests failed: $passed passed, $failed failed."
	exit 1
}

Write-Output "Firmware tests passed: $passed assertions."
