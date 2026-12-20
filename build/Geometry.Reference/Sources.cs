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

    private static void Inventory()
    {
        ValidateCurrent(requireClean: true);
        var workspace = Path.Combine(SolidCraft, "solidcore");
        if (!File.Exists(Path.Combine(workspace, "Cargo.toml")) ||
            !File.Exists(Path.Combine(workspace, "crates", "solidcore", "Cargo.toml")))
            throw new InvalidDataException("The pinned SolidCore Cargo workspace is incomplete.");

        var crates = Run("git", SolidCraft, "ls-tree", "-r", "--name-only", "-z", Pin.SourceTree, "--", "crates")
            .Split('\0', StringSplitOptions.RemoveEmptyEntries)
            .Count(path => path.EndsWith("/Cargo.toml", StringComparison.Ordinal) && path.Count(character => character == '/') == 2);
        Console.WriteLine($"SolidCore {Pin.Commit}: {crates} crate manifests in source tree {Pin.SourceTree}.");
    }
}
