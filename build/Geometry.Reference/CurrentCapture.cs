using System.Globalization;
using System.Text.Json;

internal static partial class Program
{
    private static void CaptureCurrent(string fixture, string? caseName, string? profile, string output, string target)
    {
        ValidateCurrent(requireClean: true);
        var environment = new Dictionary<string, string> { ["RUSTUP_TOOLCHAIN"] = Pin.RustToolchain };
        var rustc = Environment.GetEnvironmentVariable("RUSTC") ?? "rustc";
        var cargo = Environment.GetEnvironmentVariable("CARGO") ?? "cargo";
        var version = Run(rustc, Root, environment, "--version").Trim();
        if (!version.StartsWith($"rustc {Pin.RustToolchain} ", StringComparison.Ordinal))
            throw new InvalidOperationException($"Expected Rust {Pin.RustToolchain}, got {version}.");

        var manifest = Path.Combine(Root, "tests", "Reference", "SolidCraftCore", "Cargo.toml");
        string[] command = ["run", "--locked", "--quiet", "--manifest-path", manifest,
            "--target-dir", Path.GetFullPath(target), "--bin", fixture];
        if (profile is not null)
            command = [.. command, "--profile", profile];
        if (caseName is not null)
            command = [.. command, "--", caseName];
        var result = Run(cargo, Root, environment, command);
        var snapshot = new Dictionary<string, object>
        {
            ["solidCraftCommit"] = Pin.SolidCraftCommit,
            ["sourceCommit"] = Pin.Commit,
            ["sourceTree"] = Pin.SourceTree,
            ["rustToolchain"] = Pin.RustToolchain,
        };

        if (result.AsSpan().TrimStart().StartsWith("{", StringComparison.Ordinal))
            AddJsonObservations(snapshot, result);
        else if (fixture == "spatial-constraints")
            AddSpatialConstraints(snapshot, result);
        else
        {
            var specification = fixture == "shared-fixtures" && caseName is not null
                ? ReadLegacyFixtures().GetValueOrDefault(caseName)
                : null;
            AddTabularObservations(snapshot, result, specification);
        }

        WriteSnapshot(output, snapshot);
    }

    private static void AddJsonObservations(Dictionary<string, object> snapshot, string result)
    {
        var payload = JsonSerializer.Deserialize<JsonElement>(result);
        var observations = payload.GetProperty("observations");
        snapshot.Add("observations", observations.Deserialize<Dictionary<string, double[]>>()
            ?? throw new InvalidDataException("The probe must emit an observations object."));
        if (payload.TryGetProperty("records", out var records))
            snapshot.Add("records", records.Deserialize<Dictionary<string, JsonElement>>()
                ?? throw new InvalidDataException("The probe's records must be an object."));
    }

    private static void AddTabularObservations(Dictionary<string, object> snapshot, string result, LegacyFixture? specification)
    {
        var observations = new Dictionary<string, double[]>(StringComparer.Ordinal);
        var records = new Dictionary<string, JsonElement>(StringComparer.Ordinal);
        var declaredRecords = specification?.Records?.ToHashSet(StringComparer.Ordinal);
        foreach (var line in ProbeLines(result))
        {
            if (line.StartsWith("record\t", StringComparison.Ordinal))
            {
                var fields = line.Split('\t', 3);
                if (fields.Length != 3)
                    throw new InvalidDataException("A record row must include its key and JSON value.");
                AddRecord(fields[1], fields[2]);
                continue;
            }

            var values = line.Split('\t', 2);
            var key = values[0];
            if (declaredRecords?.Contains(key) == true)
            {
                if (values.Length != 2)
                    throw new InvalidDataException($"Missing JSON value for record '{key}'.");
                AddRecord(key, values[1]);
                continue;
            }

            if (key.Length == 0 || !observations.TryAdd(key,
                    values.Length == 1 ? [] : Array.ConvertAll(values[1].Split('\t'),
                        value => double.Parse(value, CultureInfo.InvariantCulture))))
                throw new InvalidDataException($"Invalid observation key '{key}'.");
        }

        snapshot.Add("observations", observations);
        if (records.Count > 0)
            snapshot.Add("records", records);

        void AddRecord(string key, string value)
        {
            if (key.Length == 0 || !records.TryAdd(key, JsonSerializer.Deserialize<JsonElement>(value)))
                throw new InvalidDataException($"Invalid or duplicate record key '{key}'.");
        }
    }

    private static void AddSpatialConstraints(Dictionary<string, object> snapshot, string result)
    {
        const int DerivativeCount = 18;
        var residuals = new Dictionary<string, List<object[]>>(StringComparer.Ordinal);
        var constructions = new Dictionary<string, object[]>(StringComparer.Ordinal);
        foreach (var line in ProbeLines(result))
        {
            var fields = line.Split('\t');
            if (fields.Length < 2)
                throw new InvalidDataException("A spatial constraint row must include its kind and key.");
            var kind = fields[0];
            var key = fields[1];
            var values = fields[2..];
            if (kind == "construction")
            {
                if (!constructions.TryAdd(key, Array.ConvertAll(values, EncodeConstraintNumber)))
                    throw new InvalidDataException($"Duplicate construction {key}.");
                continue;
            }

            if (!residuals.TryGetValue(kind, out var rows))
            {
                rows = [];
                residuals.Add(kind, rows);
            }

            if (int.Parse(key, CultureInfo.InvariantCulture) != rows.Count || values.Length != 1 + DerivativeCount)
                throw new InvalidDataException($"Invalid residual row {kind}/{key}.");
            rows.Add(Array.ConvertAll(values, EncodeConstraintNumber));
        }

        snapshot.Add("residuals", residuals);
        snapshot.Add("constructions", constructions);
    }

    private static object EncodeConstraintNumber(string value)
    {
        var number = value switch
        {
            "inf" or "+inf" => double.PositiveInfinity,
            "-inf" => double.NegativeInfinity,
            _ => double.Parse(value, CultureInfo.InvariantCulture),
        };
        return double.IsFinite(number) ? number : number.ToString(CultureInfo.InvariantCulture);
    }

    private static void CaptureSketch(string probe, string output, string target)
    {
        var probeDirectory = Path.Combine(Root, "tests", "Reference", "Sketch");
        var source = Path.Combine(probeDirectory, $"{probe}.rs");
        if (probe.Length == 0 || probe.Any(character => !char.IsAsciiLetterOrDigit(character) && character != '_') ||
            !File.Exists(source))
            throw new ArgumentException($"Unknown Sketch probe '{probe}'.");

        var gitlink = Run("git", Root, "rev-parse", ":externals/solidcraft").Trim();
        var checkout = Run("git", SolidCraft, "rev-parse", "HEAD").Trim();
        if (checkout != gitlink || gitlink != Pin.SolidCraftCommit ||
            Run("git", SolidCraft, "status", "--porcelain", "--untracked-files=no").Length != 0)
            throw new InvalidOperationException("Capture requires the clean, pinned SolidCraft checkout.");

        var cargo = Environment.GetEnvironmentVariable("CARGO") ?? "cargo";
        var rustc = Environment.GetEnvironmentVariable("RUSTC") ?? "rustc";
        target = Path.GetFullPath(target);
        string[] build = ["build", "--locked", "-p", "solidcraft-sketch", "--lib", "--target-dir", target];
        var debug = Path.Combine(target, "debug");
        var executable = Path.Combine(target, OperatingSystem.IsWindows() ? $"{probe}.exe" : probe);
        var sketchLibrary = Path.Combine(debug, "libsolidcraft_sketch.rlib");
        List<string> compile = ["--edition=2024", source, "--extern", $"solidcraft_sketch={sketchLibrary}",
            "-L", $"dependency={Path.Combine(debug, "deps")}", "-o", executable];
        var dependency = probe switch
        {
            "wire_constraints" => "solidcraft_kernel",
            "freeform_offsets" or "freeform_chain_offsets" => "solidcraft_geom",
            _ => null,
        };
        if (dependency is null)
        {
            Run(cargo, SolidCraft, build);
        }
        else
        {
            var artifacts = Run(cargo, SolidCraft, [.. build, "--message-format=json"]);
            compile.AddRange(["--extern", $"{dependency}={FindSketchDependency(artifacts, dependency)}"]);
        }

        Run(rustc, SolidCraft, compile.ToArray());
        var cases = JsonSerializer.Deserialize<JsonElement>(Run(executable, Root));
        WriteSnapshot(output, new { commit = gitlink, cases });
    }

    private static string FindSketchDependency(string output, string dependency)
    {
        var paths = new HashSet<string>(StringComparer.Ordinal);
        foreach (var line in ProbeLines(output))
        {
            using var document = JsonDocument.Parse(line);
            var message = document.RootElement;
            if (message.GetProperty("reason").GetString() != "compiler-artifact" ||
                message.GetProperty("target").GetProperty("name").GetString() != dependency)
                continue;
            foreach (var filename in message.GetProperty("filenames").EnumerateArray())
            {
                if (filename.GetString() is { } path && path.EndsWith(".rlib", StringComparison.Ordinal))
                    paths.Add(path);
            }
        }

        return paths.Count == 1 ? paths.Single() : throw new InvalidDataException(
            $"The probe requires the exact {dependency} artifact used by the Sketch build.");
    }

    private static IEnumerable<string> ProbeLines(string output)
    {
        using var reader = new StringReader(output);
        while (reader.ReadLine() is { } line)
            yield return line;
    }
}
