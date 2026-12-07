namespace TedToolkit.Geometry.Convert;

/// <summary>The encoding of a legacy SolidCore geometry database record.</summary>
public enum LegacyDatabaseEncoding
{
    /// <summary>Whitespace-delimited ASCII with the legacy line labels.</summary>
    Ascii,
    /// <summary>Little-endian binary with eight-byte long fields.</summary>
    BinaryLittleEndian,
    /// <summary>Big-endian binary with eight-byte long fields.</summary>
    BinaryBigEndian,
}
