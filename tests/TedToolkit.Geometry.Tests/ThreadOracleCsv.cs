using Microsoft.VisualBasic.FileIO;

namespace TedToolkit.Geometry.Tests;

internal static class ThreadOracleCsv
{
    internal static IEnumerable<Dictionary<string, string>> Read(string filename)
    {
        using var parser = new TextFieldParser(Path.Combine(AppContext.BaseDirectory, "Reference", filename));
        parser.SetDelimiters(",");
        parser.TrimWhiteSpace = false;
        var columns = parser.ReadFields() ?? throw new InvalidDataException($"Missing header in {filename}.");
        while (!parser.EndOfData)
        {
            var cells = parser.ReadFields();
            if (cells == null || cells.Length != columns.Length)
                throw new InvalidDataException($"Incomplete row in {filename} at line {parser.LineNumber}.");
            yield return columns.Zip(cells).ToDictionary(pair => pair.First, pair => pair.Second, StringComparer.Ordinal);
        }
    }
}
