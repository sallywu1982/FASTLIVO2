# Generate a native VS 2026 solution with the local C++ port and existing offline packages.
param(
    [ValidateSet('Release','RelWithDebInfo')][string]$Configuration = 'Release',
    [switch]$Build,
    [switch]$Baseline
)
$ErrorActionPreference = 'Stop'
$root = $PSScriptRoot
$workspace = Split-Path -Parent $root
$outputDir = Join-Path $root 'build\vs2026'

$locator = "${env:ProgramFiles(x86)}\Microsoft Visual Studio\Installer\vswhere.exe"
$vsPath = & $locator -version '[18.0,19.0)' -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath
if (!$vsPath) { throw 'Visual Studio 2026 with the x64 C++ tools is required.' }
$cmake = "$vsPath\Common7\IDE\CommonExtensions\Microsoft\CMake\CMake\bin\cmake.exe"
$vcpkg = (Get-Item "$workspace\FAST_LIVO2_HU\ENV\vcpkg\scripts\buildsystems\vcpkg.cmake").FullName
$deps = (Get-Item "$workspace\FAST_LIVO2_HU\src\livo_core\build\vcpkg_installed").FullName
$configArgs = @(
    '-G', 'Visual Studio 18 2026', '-A', 'x64', '-T', 'v145',
    '-DCMAKE_CONFIGURATION_TYPES=Release;RelWithDebInfo', "-DCMAKE_TOOLCHAIN_FILE=$vcpkg",
    '-DVCPKG_TARGET_TRIPLET=x64-windows-static', '-DVCPKG_MANIFEST_INSTALL=OFF',
    "-DVCPKG_INSTALLED_DIR=$deps"
)
if ($Baseline) {
    $base = Join-Path $root 'Tests\build\baseline'
    $runtime = ($base -replace '\\','/') + '/runtime/'
    & $cmake -S "$workspace\livo2_rt" -B $base @configArgs "-DLIVO_ROOT_DIR:STRING=$runtime" '-DCMAKE_CXX_FLAGS_INIT=/MP4'
    if ($LASTEXITCODE -ne 0) { throw 'Baseline configure failed.' }
    & $cmake --build $base --config $Configuration --target replay_runner --parallel 3
    if ($LASTEXITCODE -ne 0) { throw 'Baseline build failed.' }
}
& $cmake -S $root -B $outputDir @configArgs
if ($LASTEXITCODE -ne 0) { throw 'CMake configure failed.' }
# Use Visual Studio's own serializer to keep configurations, exclusions and dependencies.
$msbuildBin = "$vsPath\MSBuild\Current\Bin"
if (-not ('MsBuildResolver' -as [type])) {
    Add-Type -TypeDefinition @"
using System;
using System.IO;
using System.Reflection;
public static class MsBuildResolver {
    public static void Register(string dir) {
        AppDomain.CurrentDomain.AssemblyResolve += (s, e) => {
            var p = Path.Combine(dir, new AssemblyName(e.Name).Name + ".dll");
            return File.Exists(p) ? Assembly.LoadFrom(p) : null;
        };
    }
}
"@
    [MsBuildResolver]::Register($msbuildBin)
}
[void][System.Reflection.Assembly]::LoadFrom("$msbuildBin\Microsoft.VisualStudio.SolutionPersistence.dll")
$reader = [Microsoft.VisualStudio.SolutionPersistence.Serializer.SolutionSerializers]::SlnXml
$writer = [Microsoft.VisualStudio.SolutionPersistence.Serializer.SolutionSerializers]::SlnFileV12
$api = [Microsoft.VisualStudio.SolutionPersistence.ISolutionSerializer]
$token = [Threading.CancellationToken]::None
$model = $api.GetMethod('OpenAsync').Invoke($reader, @("$outputDir\FAST_LIVO2_Modular.slnx", $token)).GetAwaiter().GetResult()
[void]$api.GetMethod('SaveAsync').Invoke($writer, @("$outputDir\FAST_LIVO2_Modular.sln", $model, $token)).GetAwaiter().GetResult()
# Put the offline executable first for the legacy .sln startup order.
$sln = Join-Path $root 'FAST_LIVO2_Modular.sln'
$solutionText = [IO.File]::ReadAllText("$outputDir\FAST_LIVO2_Modular.sln")
# The root solution references the same generated projects under build/.
$solutionText = [regex]::Replace($solutionText, '(?m)^(Project\("[^"]+"\) = "[^"]+", ")([^"]+\.vcxproj)"', '${1}build\vs2026\${2}"')

$block = [regex]::Match($solutionText, '(?ms)^Project\("[^"]+"\) = "replay_runner",.*?^EndProject\r?\n')
if (-not $block.Success) { throw 'replay_runner project not found.' }
$solutionText = $solutionText.Remove($block.Index, $block.Length)
$first = $solutionText.IndexOf('Project("')
$solutionText = $solutionText.Insert($first, $block.Value)
[IO.File]::WriteAllText($sln, $solutionText, [Text.UTF8Encoding]::new($false))
Write-Output "Ready: $sln"
if ($Build) {
    $msbuild = "$vsPath\MSBuild\Current\Bin\amd64\MSBuild.exe"
    & $msbuild $sln /nologo /m:3 "/p:Configuration=$Configuration" /p:Platform=x64 /v:minimal
    if ($LASTEXITCODE -ne 0) { throw "Failed to build $Configuration" }
}
