// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's geom/form_curves.rs.

namespace TedToolkit.Geometry;

public static partial class FormCurveGeometry3d
{
    /// <summary>Tests both orientations of a pair of directed edges using their endpoints.</summary>
    public static (bool Forward, bool Reversed) MatchEndpointDirections(LineSegment3d first, LineSegment3d second, double tolerance) =>
        (StationsAgree(first.Start, second.Start, tolerance) && StationsAgree(first.End, second.End, tolerance),
            StationsAgree(first.Start, second.End, tolerance) && StationsAgree(first.End, second.Start, tolerance));

    /// <summary>Nominates a reversed rim shift before full curve qualification.</summary>
    /// <param name="first">The directed edge endpoints of the first rim.</param>
    /// <param name="second">The directed edge endpoints of the second rim.</param>
    /// <param name="tolerance">The finite nonnegative endpoint distance tolerance.</param>
    /// <param name="phase">The starting edge index on the second rim for a unique match, or minus one.</param>
    public static RimPhaseStatus MatchReversedRimPhase(ReadOnlySpan<LineSegment3d> first, ReadOnlySpan<LineSegment3d> second,
        double tolerance, out int phase)
    {
        phase = -1;
        var count = first.Length;
        if (count != second.Length || count is < 3 or > 256 || !(tolerance >= 0 && double.IsFinite(tolerance)))
            return RimPhaseStatus.Missing;
        for (var shift = 0; shift < count; shift++)
        {
            var i = 0;
            while (i < count && MatchEndpointDirections(first[i], second[(shift + count - i) % count], tolerance).Reversed)
                i++;
            if (i != count)
                continue;
            if (phase >= 0)
            {
                phase = -1;
                return RimPhaseStatus.Ambiguous;
            }
            phase = shift;
        }
        return phase < 0 ? RimPhaseStatus.Missing : RimPhaseStatus.Unique;
    }

    /// <summary>Expresses homogeneous controls in the supplied definition frame and scales weights by the first weight.</summary>
    public static bool TryGetRationalControlsInFrame(ReadOnlySpan<HomogeneousPoint3d> controls, Transform3d toDefinitionFrame,
        out Point3d[] points, out double[] weights)
    {
        points = [];
        weights = [];
        if (controls.Length is < 2 or > 256 || !(controls[0].Weight > 0 && double.IsFinite(controls[0].Weight)))
            return false;
        var positions = new Point3d[controls.Length];
        var normalized = new double[controls.Length];
        var first = controls[0].Weight;
        for (var i = 0; i < controls.Length; i++)
        {
            var control = controls[i];
            var weight = control.Weight / first;
            if (!(weight > 0 && double.IsFinite(weight)) || !control.TryGetCartesianPoint(out var point))
                return false;
            var placed = toDefinitionFrame.Transform(point);
            if (!placed.IsFinite)
                return false;
            positions[i] = placed;
            normalized[i] = weight;
        }
        points = positions;
        weights = normalized;
        return true;
    }

    /// <summary>Tests whether ordered controls follow the original positions after translation and uniform positive scaling.</summary>
    /// <remarks>Control order retains the original seam and direction.</remarks>
    public static bool ControlsFollow(ReadOnlySpan<Point3d> saved, ReadOnlySpan<Point3d> current)
    {
        if (saved.Length != current.Length || saved.Length is < 2 or > 256 ||
            !CatmullClarkSubdivision3d.TryGetCentroid(saved, out var before) || !CatmullClarkSubdivision3d.TryGetCentroid(current, out var after))
            return false;
        var oldSize = 0d;
        var newSize = 0d;
        var coordinateSize = 0d;
        for (var i = 0; i < saved.Length; i++)
        {
            oldSize += saved[i].OffsetFrom(before).LengthSquared;
            newSize += current[i].OffsetFrom(after).LengthSquared;
            coordinateSize = Math.Max(coordinateSize, current[i].MaximumMagnitude);
        }
        var scale = Math.Sqrt(newSize / oldSize);
        if (scale is not (>= 1e-9 and <= 1e9))
            return false;
        var extent = Math.Sqrt(newSize / saved.Length);
        var tolerance = extent * 1e-8 + coordinateSize * 64 * MachineEpsilon;
        if (!(tolerance < extent * .01 && double.IsFinite(tolerance)))
            return false;
        for (var i = 0; i < saved.Length; i++)
            if (!StationsAgree(after.Along(saved[i].OffsetFrom(before), scale), current[i], tolerance))
                return false;
        return true;
    }

    /// <summary>Tests continued spline controls using only a refinement-scaled arithmetic roundoff allowance.</summary>
    public static bool ContinuedControlAgrees(Point3d actual, Point3d expected, int refinementLevels)
    {
        if (refinementLevels < 0 || !actual.IsFinite || !expected.IsFinite)
            return false;
        var scale = Math.Max(1, Math.Max(actual.MaximumMagnitude, expected.MaximumMagnitude));
        var count = 1d + refinementLevels;
        return StationsAgree(actual, expected, 128 * MachineEpsilon * scale * (count * count));
    }
}
