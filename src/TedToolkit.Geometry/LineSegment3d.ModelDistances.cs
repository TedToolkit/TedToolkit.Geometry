// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's nurbs/geom.rs segment distances. See NOTICE.

namespace TedToolkit.Geometry;

public readonly partial record struct LineSegment3d
{
    /// <summary>Measures distance to the closed segment using the model's collapse tolerance.</summary>
    /// <param name="point">A finite point.</param>
    /// <param name="collapseTolerance">A finite nonnegative segment length threshold in model units.</param>
    /// <returns>The perpendicular distance, the nearest endpoint distance, or the distance to the
    /// midpoint when the segment length is strictly less than the threshold.</returns>
    /// <exception cref="ArgumentException">The point or an endpoint is nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is negative or nonfinite.</exception>
    /// <exception cref="ArithmeticException">A zero-length segment has zero collapse tolerance or the distance is nonfinite.</exception>
    public double GetDistanceTo(Point3d point, double collapseTolerance = 1e-7) =>
        MeasureModelDistance(point, collapseTolerance, perpendicularOnly: false).Distance;

    /// <summary>Measures the perpendicular distance when its foot lies on the closed segment.</summary>
    /// <param name="point">A finite point.</param>
    /// <param name="distance">The distance on success, otherwise zero.</param>
    /// <param name="collapseTolerance">A finite nonnegative segment length threshold in model units.</param>
    /// <returns>True for a foot within the segment, including either endpoint. When the segment is
    /// shorter than the threshold, returns true with the distance to its midpoint.</returns>
    /// <inheritdoc cref="GetDistanceTo" path="/exception"/>
    public bool TryGetPerpendicularDistanceTo(Point3d point, out double distance, double collapseTolerance = 1e-7)
    {
        var measurement = MeasureModelDistance(point, collapseTolerance, perpendicularOnly: true);
        distance = measurement.Distance;
        return measurement.HasFoot;
    }

    private (double Distance, bool HasFoot) MeasureModelDistance(Point3d point, double collapseTolerance, bool perpendicularOnly)
    {
        if (!(collapseTolerance >= 0 && double.IsFinite(collapseTolerance)))
            throw new ArgumentOutOfRangeException(nameof(collapseTolerance));
        if (!point.IsFinite || !Start.IsFinite || !End.IsFinite)
            throw new ArgumentException("Segment distances require finite positions.");

        var start = ScaledVector3d.From(Start.OffsetFrom(default));
        var end = ScaledVector3d.From(End.OffsetFrom(default));
        var query = ScaledVector3d.From(point.OffsetFrom(default));
        var chord = end.Subtract(start);
        var length = chord.Length;
        if (ScaledNumber.From(collapseTolerance).Subtract(length).Significand > 0)
            return (ReadDistance(query.Subtract(start.Add(chord.Scale(ScaledNumber.From(.5)))).Length), true);
        if (length.IsZero)
            throw new ArithmeticException("A zero-length segment requires a positive collapse tolerance.");

        var fromStart = query.Subtract(start);
        if (fromStart.Dot(chord).Significand < 0)
            return (perpendicularOnly ? 0 : ReadDistance(fromStart.Length), false);
        var fromEnd = query.Subtract(end);
        if (fromEnd.Dot(chord).Significand > 0)
            return (perpendicularOnly ? 0 : ReadDistance(fromEnd.Length), false);
        return (ReadDistance(fromStart.Cross(chord).Length.Divide(length)), true);

        static double ReadDistance(ScaledNumber scaled)
        {
            var distance = scaled.ToDouble();
            return double.IsFinite(distance) ? distance : throw new ArithmeticException("The segment distance exceeds the finite range.");
        }
    }
}
