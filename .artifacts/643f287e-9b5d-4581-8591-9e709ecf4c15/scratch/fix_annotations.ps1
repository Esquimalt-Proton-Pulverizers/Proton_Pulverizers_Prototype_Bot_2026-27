$path = "C:\Users\Charlie\Documents\GitHub\Proton_Pulverizers_Prototype_Bot_2026-27\FtcRobotController\src\main\java\org\firstinspires\ftc\robotcontroller\external\samples"
$files = Get-ChildItem -Recurse -Filter "*.java" -Path $path

$old1 = '@Autonomous(disabled = true)('
$new1 = '@Autonomous(disabled = true, '
$old2 = '@TeleOp(disabled = true)('
$new2 = '@TeleOp(disabled = true, '

foreach ($file in $files) {
    $content = Get-Content $file.FullName -Raw
    $original = $content
    $content = $content.Replace($old1, $new1)
    $content = $content.Replace($old2, $new2)
    if ($content -ne $original) {
        Set-Content -Path $file.FullName -Value $content
        Write-Host "Fixed: $($file.Name)"
    }
}
Write-Host "Done."
