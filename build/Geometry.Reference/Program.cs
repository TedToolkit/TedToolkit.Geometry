using System.Diagnostics;
using System.Text;
using System.Text.Json;

internal static partial class Program
{
    private const string Usage = """
        Geometry.Reference commands
          current --fixture NAME --output PATH [--case NAME] [--profile NAME] [--target-dir PATH]
          sketch --probe NAME --output PATH [--target-dir PATH]
          prepare-legacy
          legacy --fixture NAME --output PATH [--cargo PATH]
          legacy-probe [--cargo PATH]
          inventory [--check]
        """;

    private static string Root { get; } = FindRoot();
    private static readonly JsonSerializerOptions SnapshotJson = new(JsonSerializerOptions.Web) { WriteIndented = true };
    private static readonly Lazy<ReferencePin> SourcePin = new(() =>
        JsonSerializer.Deserialize<ReferencePin>(File.ReadAllText(Path.Combine(Root, "solidcore-pin.json")), SnapshotJson)
        ?? throw new InvalidDataException("The SolidCore pin is empty."));

    private static string SolidCraft => Path.Combine(Root, "externals", "solidcraft");
    private static string ReferenceDirectory => Path.Combine(Root, ".reference");
    private static string LegacyCheckout => Path.Combine(ReferenceDirectory, "solidcore-legacy");
    private static ReferencePin Pin => SourcePin.Value;

    private static int Main(string[] arguments)
    {
        if (arguments.Length == 0 || arguments is ["--help"] or ["-h"])
        {
            Console.WriteLine(Usage);
            return 0;
        }

        try
        {
            var options = new CommandOptions(arguments);
            switch (arguments[0])
            {
                case "current":
                    var fixture = options.Require("--fixture");
                    var currentOutput = options.Require("--output");
                    var currentCase = options.Take("--case");
                    var currentProfile = options.Take("--profile");
                    var currentTarget = options.Take("--target-dir") ?? Path.Combine(ReferenceDirectory, "solidcraft-core-probes");
                    options.Complete();
                    CaptureCurrent(fixture, currentCase, currentProfile, currentOutput, Path.GetFullPath(currentTarget));
                    break;
                case "sketch":
                    var probe = options.Take("--probe") ?? "point_constraints";
                    var sketchOutput = options.Require("--output");
                    var sketchTarget = options.Take("--target-dir") ?? Path.Combine(ReferenceDirectory, "sketch-rust-target");
                    options.Complete();
                    CaptureSketch(probe, sketchOutput, Path.GetFullPath(sketchTarget));
                    break;
                case "prepare-legacy":
                    options.Complete();
                    PrepareLegacy();
                    Console.WriteLine($"Historical SolidCore {Pin.LegacyFixtureCommit} at {LegacyCheckout}");
                    break;
                case "legacy":
                    var legacyFixture = options.Take("--fixture") ?? "hollow-cylinder";
                    var legacyOutput = options.Require("--output");
                    var legacyCargo = options.Take("--cargo") ?? "cargo";
                    options.Complete();
                    CaptureLegacy(legacyFixture, legacyOutput, legacyCargo);
                    break;
                case "legacy-probe":
                    var probeCargo = options.Take("--cargo") ?? "cargo";
                    options.Complete();
                    Console.WriteLine(BuildLegacyProbe(probeCargo));
                    break;
                case "inventory":
                    var checkOnly = options.Check;
                    options.Complete();
                    Inventory(checkOnly);
                    break;
                default:
                    throw new ArgumentException($"Unknown command '{arguments[0]}'. Run with --help for usage.");
            }

            return 0;
        }
        catch (Exception exception) when (exception is ArgumentException or IOException or JsonException
            or InvalidOperationException or System.ComponentModel.Win32Exception)
        {
            Console.Error.WriteLine(exception.Message);
            return 1;
        }
    }

    private static string FindRoot()
    {
        for (var directory = new DirectoryInfo(AppContext.BaseDirectory); directory is not null; directory = directory.Parent)
        {
            if (File.Exists(Path.Combine(directory.FullName, "solidcore-pin.json")))
                return directory.FullName;
        }

        throw new DirectoryNotFoundException("The reference tool must run from a Geometry repository build.");
    }

    private static string Run(string executable, string workingDirectory, params string[] arguments) =>
        Run(executable, workingDirectory, null, arguments);

    private static string Run(string executable, string workingDirectory,
        IReadOnlyDictionary<string, string>? environment, params string[] arguments)
    {
        var startInfo = new ProcessStartInfo(executable)
        {
            WorkingDirectory = workingDirectory,
            UseShellExecute = false,
            RedirectStandardOutput = true,
            StandardOutputEncoding = Encoding.UTF8
        };
        foreach (var argument in arguments)
            startInfo.ArgumentList.Add(argument);

        if (environment is not null)
        {
            foreach (var (key, value) in environment)
                startInfo.Environment[key] = value;
        }

        using var process = Process.Start(startInfo) ?? throw new InvalidOperationException($"Could not start {executable}.");
        var output = process.StandardOutput.ReadToEnd();
        process.WaitForExit();
        if (process.ExitCode != 0)
            throw new InvalidOperationException($"{executable} {string.Join(' ', arguments)} exited with code {process.ExitCode}.");
        return output;
    }

    private static void WriteSnapshot(string output, object value) =>
        WriteText(output, JsonSerializer.Serialize(value, SnapshotJson) + "\n");

    private static void WriteText(string output, string text)
    {
        var destination = Path.GetFullPath(output);
        var directory = Path.GetDirectoryName(destination)!;
        Directory.CreateDirectory(directory);
        var temporary = Path.Combine(directory, $".geometry-reference-{Guid.NewGuid():N}.tmp");
        try
        {
            File.WriteAllText(temporary, text, new UTF8Encoding(encoderShouldEmitUTF8Identifier: false));
            File.Move(temporary, destination, overwrite: true);
        }
        finally
        {
            File.Delete(temporary);
        }
    }

    private sealed record ReferencePin(string Repository, string Commit, string RustToolchain, string LegacyFixtureCommit,
        string SolidCraftCommit, string SourceTree);

    private sealed class CommandOptions
    {
        private readonly Dictionary<string, string> _values = new(StringComparer.Ordinal);

        public CommandOptions(string[] arguments)
        {
            for (var index = 1; index < arguments.Length; index++)
            {
                var option = arguments[index];
                if (arguments[0] == "inventory" && option == "--check" && !Check)
                {
                    Check = true;
                    continue;
                }

                if (!option.StartsWith("--", StringComparison.Ordinal) || index + 1 == arguments.Length ||
                    arguments[index + 1].StartsWith("--", StringComparison.Ordinal))
                    throw new ArgumentException($"Expected an option and value at '{option}'.");
                if (!_values.TryAdd(option, arguments[++index]))
                    throw new ArgumentException($"Duplicate option '{option}'.");
            }
        }

        public bool Check { get; }

        public string? Take(string option) => _values.Remove(option, out var value) ? value : null;

        public string Require(string option) => Take(option) ?? throw new ArgumentException($"Missing {option}.");

        public void Complete()
        {
            if (_values.Count != 0)
                throw new ArgumentException($"Unknown options: {string.Join(", ", _values.Keys)}.");
        }
    }
}
