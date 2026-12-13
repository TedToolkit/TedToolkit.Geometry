using System.Security.Cryptography;
using System.Text;

namespace TedToolkit.Geometry.Tests;

internal static class TextFixture
{
    internal static string ComputeSha256(ReadOnlySpan<byte> bytes)
    {
        // Git can check out text fixtures with CRLF. Hash the pinned LF representation,
        // preserving every other byte, including lone carriage returns.
        if (bytes.IndexOf("\r\n"u8) >= 0)
        {
            var text = Encoding.Latin1.GetString(bytes);
            bytes = Encoding.Latin1.GetBytes(text.Replace("\r\n", "\n", StringComparison.Ordinal));
        }

        return System.Convert.ToHexString(SHA256.HashData(bytes));
    }
}
