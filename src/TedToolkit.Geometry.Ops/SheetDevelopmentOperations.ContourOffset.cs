// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's portable contour offset operation. See NOTICE.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class SheetDevelopmentOperations
{
    /// <summary>Offsets a portable contour flange profile across the thickness of the sheet.</summary>
    /// <param name="segments">The ordered contour segments.</param>
    /// <param name="depth">The signed displacement in model units, measured away from material.</param>
    /// <param name="thickness">The thickness used to check circular profiles where the material lies toward the center.</param>
    /// <param name="materialOnLeft">True when the left side of the contour contains material.</param>
    /// <param name="smoothAngle">The largest angular turn in radians that retains the common normal.</param>
    /// <param name="closed">Whether the final segment rejoins the first one.</param>
    /// <param name="shifted">The shifted portable line, arc and retained free-form segments.</param>
    /// <param name="refusal">The offset construction failure.</param>
    /// <returns>True when the offset segments can meet at their successive corners.</returns>
    public static bool TryOffsetContour(ReadOnlySpan<ProfileSegmentRecord> segments, double depth, double thickness,
        bool materialOnLeft, double smoothAngle, bool closed, out ImmutableArray<ProfileSegmentRecord> shifted,
        out SheetContourOffsetRefusal refusal)
    {
        shifted = [];
        var profile = new PlanarProfileSegment[segments.Length];
        for (var i = 0; i < profile.Length; i++)
            profile[i] = PlanarProfileConverter.ToKernel(segments[i]);
        if (!SheetLayout.TryOffsetContour(profile, depth, thickness, materialOnLeft, smoothAngle, closed, out var offset, out refusal))
            return false;
        shifted = [.. offset.Select(PlanarProfileConverter.ToRecord)];
        return true;
    }
}
