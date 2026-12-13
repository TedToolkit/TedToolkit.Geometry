using System.Globalization;
using System.IO.Compression;
using System.Text.Json;
using System.Text.Json.Serialization;

internal static partial class Program
{
    private const string LegacyBinary = "geometry-solidcore-reference";

    private static string[] LegacyCargoArguments(string action, string binary) =>
    [
        $"+{Pin.RustToolchain}", action, "--quiet", "--locked",
        "--manifest-path", Path.Combine(Root, "tests", "Reference", "SolidCore", "Cargo.toml"),
        "--target-dir", Path.Combine(Root, ".reference", "solidcore-target"),
        "--bin", binary,
    ];

    private static Dictionary<string, LegacyFixture> ReadLegacyFixtures()
    {
        var catalog = Path.Combine(AppContext.BaseDirectory, "LegacyFixtures.json");
        return JsonSerializer.Deserialize<Dictionary<string, LegacyFixture>>(
            File.ReadAllText(catalog), JsonSerializerOptions.Web)!;
    }

    private static void CaptureLegacy(string fixture, string output, string cargo)
    {
        var fixtures = ReadLegacyFixtures();
        if (!fixtures.TryGetValue(fixture, out var specification))
            throw new ArgumentException($"Unknown historical fixture '{fixture}'.");

        ValidateLegacy();
        var command = new List<string>(LegacyCargoArguments("run", specification.Binary ?? LegacyBinary));
        if (specification.Feature is { } feature)
            command.AddRange(["--features", feature]);
        command.AddRange(["--", fixture]);

        var probeOutput = ReadLegacyProbe(fixture, cargo, command);
        var observations = new Dictionary<string, double[]>(StringComparer.Ordinal);
        var records = new Dictionary<string, JsonElement>(StringComparer.Ordinal);
        var recordGroups = new HashSet<string>(specification.Records ?? [], StringComparer.Ordinal);
        using var lines = new StringReader(probeOutput);
        while (lines.ReadLine() is { } line)
        {
            var fields = line.Split('\t');
            var name = fields[0];
            if (recordGroups.Contains(name))
                records[name] = JsonSerializer.Deserialize<JsonElement>(fields[1]);
            else
                observations[name] = Array.ConvertAll(fields[1..], value =>
                    double.Parse(value, NumberStyles.Float, CultureInfo.InvariantCulture));
        }

        ValidateLegacyGroups(fixture, "observation", specification.Observations, observations.Keys);
        ValidateLegacyGroups(fixture, "record", recordGroups, records.Keys);
        WriteSnapshot(output, new LegacySnapshot(Pin.LegacyFixtureCommit, Pin.RustToolchain,
            observations, records.Count > 0 ? records : null));
    }

    private static void ValidateLegacyGroups(string fixture, string kind, IEnumerable<string> expected,
        IEnumerable<string> actual)
    {
        var missing = expected.Except(actual).Order(StringComparer.Ordinal).ToArray();
        var unexpected = actual.Except(expected).Order(StringComparer.Ordinal).ToArray();
        if (missing.Length > 0 || unexpected.Length > 0)
            throw new InvalidDataException($"Unexpected {kind} groups for '{fixture}'. " +
                $"Missing [{string.Join(", ", missing)}]. Unexpected [{string.Join(", ", unexpected)}].");
    }

    private static string ReadLegacyProbe(string fixture, string cargo, List<string> command)
    {
        var meshData = fixture switch
        {
            "pole-reach" => "rig_tapered_text_cut_over_block_edge",
            "rivet-sheet" => "rig_rivet_flush_heads_sheet",
            _ => null,
        };
        if (meshData is null && fixture != "geometric-queries")
            return Run(cargo, Root, command.ToArray());

        var temporary = Directory.CreateTempSubdirectory("geometry-reference-");
        try
        {
            if (meshData is not null)
            {
                var target = Path.Combine(temporary.FullName, $"{meshData}.json");
                var source = Path.Combine(LegacyCheckout, "crates", "solidcore-tess", "tests", "data",
                    $"{meshData}.json.gz");
                DecompressLegacyData(source, target);
                command.Add(target);
            }
            else
            {
                var corpus = Path.Combine(LegacyCheckout, "crates", "solidcore", "tests", "kernel_cases", "surfaces");
                foreach (var name in new[]
                {
                    "cov-untrim-sheet-hole-in-place", "cov-untrim-solid-top-face-copied-out",
                    "cov-untrim-cylinder-sheet-hole-in-place",
                })
                    DecompressLegacyData(Path.Combine(corpus, $"{name}.bodies.json.gz"),
                        Path.Combine(temporary.FullName, $"{name}.json"));
                command.Add(temporary.FullName);
            }
            return Run(cargo, Root, command.ToArray());
        }
        finally
        {
            temporary.Delete(recursive: true);
        }
    }

    private static void DecompressLegacyData(string source, string target)
    {
        using var file = File.OpenRead(source);
        using var compressed = new GZipStream(file, CompressionMode.Decompress);
        using var unpacked = File.Create(target);
        compressed.CopyTo(unpacked);
    }

    private static string BuildLegacyProbe(string cargo)
    {
        ValidateLegacy();
        var result = Run(cargo, Root, [.. LegacyCargoArguments("build", LegacyBinary), "--message-format=json"]);
        using var lines = new StringReader(result);
        while (lines.ReadLine() is { } line)
        {
            using var message = JsonDocument.Parse(line);
            var artifact = message.RootElement;
            if (artifact.GetProperty("reason").GetString() == "compiler-artifact" &&
                artifact.GetProperty("target").GetProperty("name").GetString() == LegacyBinary &&
                artifact.GetProperty("executable").GetString() is { } executable)
                return Path.GetFullPath(executable, Root);
        }
        throw new InvalidDataException($"Cargo did not report an executable for '{LegacyBinary}'.");
    }

    private sealed record LegacyFixture(string? Binary, string? Feature, string[] Observations, string[]? Records);

    private sealed record LegacySnapshot(string SourceCommit, string RustToolchain,
        Dictionary<string, double[]> Observations,
        [property: JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingNull)] Dictionary<string, JsonElement>? Records);
}
