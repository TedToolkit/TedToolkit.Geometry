// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the native volume dispatch and map links in surface/volume/p2.rs.

using System.Buffers.Text;
using static TedToolkit.Geometry.Convert.LegacyGeometryFormat;

namespace TedToolkit.Geometry.Convert;

internal static class LegacyVolumeMapReader
{
    private const long AffineTransformVolumeType = 22008;
    private const long BendVolumeType = 22006;
    private const long TwistVolumeType = 22011;
    private const long UnbendVolumeType = 22010;

    internal static VolumeMap3d Read(ref LegacyDatabaseReader reader, VolumeInputSpace inputSpace, int depth,
        bool allowDeformation, bool allowNext, bool allowDeformationChain)
    {
        var stored = new List<VolumeMap3d.StoredStage>();
        ReadStages(ref reader, depth, allowDeformation, allowNext, allowDeformationChain, stored);
        stored.Reverse();
        return VolumeMap3d.FromStoredSequence([.. stored], inputSpace);
    }

    internal static bool ReadMixedInputFlag(ref LegacyDatabaseReader reader)
    {
        // The surface and curve envelopes write this flag as text even in binary records.
        var line = reader.ReadRequiredAsciiLine();
        while (!line.IsEmpty && line[0] is (byte)' ' or >= 9 and <= 13)
            line = line[1..];
        if (!Utf8Parser.TryParse(line, out int value, out var consumed))
            throw reader.Invalid("The embedded volume is missing its textual input-space flag.");
        foreach (var suffix in line[consumed..])
            if (suffix is not (>= 0x20 and <= 0x7e or 9 or 11 or 12 or 13))
                throw reader.Invalid("The embedded volume has non-ASCII bytes in its textual input-space flag.");
        return value != 0;
    }

    private static void ReadStages(ref LegacyDatabaseReader reader, int depth, bool allowDeformation, bool allowNext,
        bool allowDeformationChain, List<VolumeMap3d.StoredStage> reversed)
    {
        if (depth >= MaximumNesting)
            throw reader.Invalid("The volume map nesting limit was exceeded.");

        var type = reader.ReadObjectType();
        VolumeMap3d volume = type switch
        {
            AffineTransformVolumeType => new AffineVolume(ReadAffineRows(ref reader)),
            BendVolumeType when allowDeformation => new BendVolume(Frame3d.Identity, ReadScalar(ref reader), ReadScalar(ref reader)),
            TwistVolumeType when allowDeformation => new TwistVolume(Frame3d.Identity, ReadScalar(ref reader), ReadScalar(ref reader)),
            UnbendVolumeType when allowDeformation => new UnbendVolume(Frame3d.Identity, ReadScalar(ref reader), ReadScalar(ref reader)),
            _ => throw new NotSupportedException($"Legacy volume map type {type} is unsupported here."),
        };
        var hasNext = ReadFlag(ref reader);
        if (hasNext && !allowNext)
            throw new NotSupportedException("A binary legacy affine volume can contain up to two sequential maps.");
        if (hasNext && type != AffineTransformVolumeType && !allowDeformationChain)
            throw new NotSupportedException("A legacy deformation chain requires a standalone geometry record.");

        // The stream stores the complete successor before this stage's orientation.
        if (hasNext)
            ReadStages(ref reader, depth + 1, allowDeformation: allowDeformationChain, allowNext: reader.IsAscii || allowDeformationChain,
                allowDeformationChain, reversed);
        reversed.Add(new(volume, ReadOrientation(ref reader, depth)));
    }

    private static Transform3d? ReadOrientation(ref LegacyDatabaseReader reader, int depth)
    {
        if (!ReadFlag(ref reader))
            return null;
        if (depth + 1 >= MaximumNesting)
            throw reader.Invalid("The volume map nesting limit was exceeded.");
        if (reader.ReadObjectType() != AffineTransformVolumeType)
            throw new NotSupportedException("A legacy volume requires an affine orientation map.");
        var orientation = ReadAffineRows(ref reader);
        if (ReadFlag(ref reader) || ReadFlag(ref reader))
            throw new NotSupportedException("A legacy volume requires a simple orientation map.");
        return orientation;
    }

    private static double ReadScalar(ref LegacyDatabaseReader reader)
    {
        var value = reader.ReadDouble();
        reader.SkipLine();
        return value;
    }

    private static Transform3d ReadAffineRows(ref LegacyDatabaseReader reader)
    {
        Span<double> matrix = stackalloc double[16];
        for (var row = 0; row < matrix.Length; row += 4)
        {
            for (var column = 0; column < 4; column++)
                matrix[row + column] = reader.ReadDouble();
            reader.SkipLine();
        }
        if (matrix[3] != 0 || matrix[7] != 0 || matrix[11] != 0 || matrix[15] != 1)
            throw new NotSupportedException("A legacy affine volume has non-affine homogeneous coefficients.");
        return Transform3d.FromRowVectorMatrix(matrix);
    }

    private static bool ReadFlag(ref LegacyDatabaseReader reader)
    {
        var flag = reader.ReadFlag();
        reader.SkipLine();
        return flag;
    }
}
