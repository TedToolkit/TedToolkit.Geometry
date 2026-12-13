using System.Text;
using System.Text.Json;
using System.Text.RegularExpressions;

internal static partial class Program
{
    private static void ValidateCurrent(bool requireClean)
    {
        if (!Directory.Exists(Path.Combine(SolidCraft, "solidcore")))
            throw new InvalidOperationException("Initialize the SolidCraft submodule to access the pinned SolidCore source.");

        var gitlink = Run("git", Root, "rev-parse", ":externals/solidcraft").Trim();
        if (gitlink != Pin.SolidCraftCommit || Run("git", SolidCraft, "rev-parse", "HEAD").Trim() != gitlink)
            throw new InvalidOperationException("The SolidCraft index and checkout must match the reference pin.");
        if (Run("git", SolidCraft, "rev-parse", "HEAD:solidcore").Trim() != Pin.SourceTree)
            throw new InvalidOperationException("The vendored SolidCore tree does not match the reference pin.");
        if (requireClean && Run("git", SolidCraft, "status", "--porcelain", "--untracked-files=all", "--", "solidcore/").Length != 0)
            throw new InvalidOperationException("The vendored SolidCore source must be clean.");
    }

    private static void ValidateLegacy() => ValidateLegacyCheckout(LegacyCheckout);

    private static void ValidateLegacyCheckout(string checkout)
    {
        if (!Path.Exists(Path.Combine(checkout, ".git")))
            throw new InvalidOperationException("Run the reference tool's prepare-legacy command before capturing a historical fixture.");
        if (Run("git", checkout, "rev-parse", "HEAD").Trim() != Pin.LegacyFixtureCommit ||
            Run("git", checkout, "status", "--porcelain").Length != 0)
            throw new InvalidOperationException("The historical SolidCore checkout must be clean and match the legacy fixture commit.");
    }

    private static void PrepareLegacy()
    {
        if (Directory.Exists(LegacyCheckout))
        {
            ValidateLegacy();
            return;
        }

        Directory.CreateDirectory(ReferenceDirectory);
        var temporary = Directory.CreateDirectory(Path.Combine(ReferenceDirectory, $".legacy-{Guid.NewGuid():N}"));
        try
        {
            var checkout = Path.Combine(temporary.FullName, "checkout");
            Run("git", temporary.FullName, "init", "--quiet", checkout);
            Run("git", checkout, "fetch", "--quiet", "--depth=1", Pin.Repository, Pin.LegacyFixtureCommit);
            Run("git", checkout, "checkout", "--quiet", "--detach", "FETCH_HEAD");
            ValidateLegacyCheckout(checkout);
            try
            {
                // A second caller may finish preparing the cache while this caller fetches it.
                Directory.Move(checkout, LegacyCheckout);
            }
            catch (IOException) when (Directory.Exists(LegacyCheckout))
            {
                ValidateLegacy();
            }
        }
        finally
        {
            DeleteTemporaryCheckout(temporary);
        }
    }

    private static void DeleteTemporaryCheckout(DirectoryInfo directory)
    {
        // Git pack files can be read-only on Windows.
        if (OperatingSystem.IsWindows())
        {
            foreach (var file in directory.EnumerateFiles("*", SearchOption.AllDirectories))
            {
                if (file.IsReadOnly)
                    file.IsReadOnly = false;
            }
        }
        directory.Delete(recursive: true);
    }

    private static void Inventory(bool checkOnly)
    {
        ValidateCurrent(requireClean: true);
        var directory = Path.Combine(SolidCraft, "solidcore", "plan", "units");
        var files = Directory.GetFiles(directory, "*.toml").Order(StringComparer.Ordinal).ToArray();
        if (files.Length == 0)
            throw new InvalidDataException("The pinned SolidCore source has no unit plan.");

        var content = new StringBuilder("unit\trust_module\tupstream_status\tplan_path\n");
        foreach (var file in files)
        {
            var fields = UnitField().Matches(File.ReadAllText(file)).ToDictionary(
                match => match.Groups[1].Value,
                match => JsonSerializer.Deserialize<string>(match.Groups[2].Value)!,
                StringComparer.Ordinal);
            if (!fields.TryGetValue("id", out var id) || id != Path.GetFileNameWithoutExtension(file) ||
                !fields.TryGetValue("rust_module", out var module) || !fields.TryGetValue("status", out var status))
                throw new InvalidDataException($"Unit plan {file} must declare its matching id, rust_module and status as basic strings.");

            var path = $"plan/units/{Path.GetFileName(file)}";
            content.AppendJoin('\t', new[] { id, module, status, path }.Select(EscapeTsvField)).Append('\n');
        }

        var output = Path.Combine(Root, "docs", "porting", "solidcore-units.tsv");
        var inventory = content.ToString();
        if (!checkOnly)
            WriteText(output, inventory);
        else if (File.ReadAllText(output).Replace("\r\n", "\n", StringComparison.Ordinal) != inventory)
            throw new InvalidDataException("The SolidCore unit inventory is out of date.");

        Console.WriteLine($"{Path.GetFileName(output)}: {files.Length} units");
    }

    private static string EscapeTsvField(string value) =>
        value.IndexOfAny(['\t', '\r', '\n', '"']) < 0 ? value : $"\"{value.Replace("\"", "\"\"")}\"";

    [GeneratedRegex("""^(id|rust_module|status)[ \t]*=[ \t]*("(?:[^"\\\r\n]|\\.)*")[ \t]*(?:#[^\r\n]*)?\r?$""",
        RegexOptions.Multiline | RegexOptions.CultureInvariant)]
    private static partial Regex UnitField();
}
