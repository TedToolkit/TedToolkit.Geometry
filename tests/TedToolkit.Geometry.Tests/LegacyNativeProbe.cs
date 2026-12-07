using System.Diagnostics;
using System.Globalization;
using System.Text;

namespace TedToolkit.Geometry.Tests;

internal static class LegacyNativeProbe
{
    internal static Task<double[]?> Evaluate(string operation, byte[] bytes, ulong version, int encoding, bool jets,
        double[] parameters) => Read("TEDTOOLKIT_LEGACY_CURVE_PROBE", bytes,
            [operation, version.ToString(CultureInfo.InvariantCulture), encoding.ToString(CultureInfo.InvariantCulture), jets ? "1" : "0",
                .. parameters.Select(parameter => parameter.ToString("R", CultureInfo.InvariantCulture))]);

    internal static async Task<double[]?> Read(string environmentVariable, byte[] bytes, params string[] arguments)
    {
        if (Environment.GetEnvironmentVariable(environmentVariable) is not { Length: > 0 } probe)
            return null;
        var start = new ProcessStartInfo(probe)
        {
            UseShellExecute = false,
            RedirectStandardInput = true,
            RedirectStandardOutput = true,
            RedirectStandardError = true,
            StandardInputEncoding = new UTF8Encoding(false),
        };
        foreach (var argument in arguments)
            start.ArgumentList.Add(argument);
        using var process = Process.Start(start) ?? throw new InvalidOperationException("The pinned Rust geometry reader did not start.");
        var output = process.StandardOutput.ReadToEndAsync();
        var error = process.StandardError.ReadToEndAsync();
        await process.StandardInput.BaseStream.WriteAsync(bytes);
        process.StandardInput.Close();
        await process.WaitForExitAsync();
        await Assert.That(process.ExitCode).IsEqualTo(0).Because(await error);
        var fields = (await output).Trim().Split('\t');
        return Array.ConvertAll(fields, field => double.Parse(field, CultureInfo.InvariantCulture));
    }
}
