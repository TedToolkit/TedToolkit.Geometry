// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the file envelope in topology/brep_data.rs and topology/brep_data_write.rs.

namespace TedToolkit.Geometry.Convert;

/// <summary>The version information preceding the geometry of a legacy B-rep database file.</summary>
/// <param name="Version">The database version, or 30 for a file without an explicit version.</param>
/// <param name="HealerVersion">The version of the healer that wrote the file, or zero before database version 42.</param>
/// <param name="BodyOffset">The byte offset at which the B-rep payload begins.</param>
public readonly record struct LegacyBrepFileHeader(ulong Version, ulong HealerVersion, int BodyOffset)
{
    private const ulong Unversioned = 30;
    internal const ulong CurrentVersion = 42;
    private const ulong CurrentHealerVersion = 10;
    private const int MaximumLabelLength = 7;

    /// <summary>Reads the B-rep file header using the supplied encoding.</summary>
    /// <param name="data">The file contents or a complete header. A headerless file needs its first body byte.</param>
    /// <param name="encoding">ASCII or the binary byte order used by the file.</param>
    /// <returns>The versions and the offset of the first payload byte.</returns>
    /// <remarks>The legacy reader skips one leading line feed before checking for a version. It treats the
    /// first byte other than a version marker as the start of a version-30 payload.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The encoding is invalid.</exception>
    /// <exception cref="InvalidDataException">The input is empty or the explicit header cannot be read.</exception>
    public static LegacyBrepFileHeader Read(ReadOnlySpan<byte> data, LegacyDatabaseEncoding encoding)
    {
        CheckEncoding(encoding);
        var start = data.StartsWith("\n"u8) ? 1 : 0;
        var reader = new LegacyDatabaseReader(data[start..], encoding);
        if (reader.PeekByte() != 'V')
            return new(Unversioned, 0, start);

        var version = ReadField(ref reader, hasHealerLabel: false);
        var healer = version >= 42 ? ReadField(ref reader, hasHealerLabel: true) : 0;
        return new(version, healer, start + reader.Position);
    }

    /// <summary>Writes the canonical header of the current legacy B-rep database format.</summary>
    /// <param name="encoding">ASCII or the binary byte order to write.</param>
    /// <returns>The encoded database and healer versions, ready to precede a payload of the same encoding.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The encoding is invalid.</exception>
    public static byte[] WriteCurrent(LegacyDatabaseEncoding encoding)
    {
        var writer = CreateWriter(encoding);
        return writer.ToArray();
    }

    internal static LegacyDatabaseWriter CreateWriter(LegacyDatabaseEncoding encoding)
    {
        CheckEncoding(encoding);
        var writer = new LegacyDatabaseWriter(encoding);
        if (writer.IsAscii)
        {
            writer.Text("Version "u8);
            writer.UnsignedLongField(CurrentVersion);
            writer.Text("Healer Version "u8);
        }
        else
        {
            writer.WriteByte((byte)'V');
            writer.UnsignedLongField(CurrentVersion);
            writer.WriteByte((byte)'H');
        }
        writer.UnsignedLongField(CurrentHealerVersion);
        return writer;
    }

    private static ulong ReadField(ref LegacyDatabaseReader reader, bool hasHealerLabel)
    {
        if (!reader.IsAscii)
        {
            _ = reader.ReadByte();
            return reader.ReadUInt64();
        }

        if (hasHealerLabel)
            reader.SkipLabelWord(MaximumLabelLength);
        reader.SkipLabelWord(MaximumLabelLength);
        var version = reader.ReadHeaderUnsignedLong();
        reader.SkipLine();
        return version;
    }

    private static void CheckEncoding(LegacyDatabaseEncoding encoding)
    {
        if (encoding is not (LegacyDatabaseEncoding.Ascii or LegacyDatabaseEncoding.BinaryLittleEndian or
            LegacyDatabaseEncoding.BinaryBigEndian))
            throw new ArgumentOutOfRangeException(nameof(encoding));
    }
}
