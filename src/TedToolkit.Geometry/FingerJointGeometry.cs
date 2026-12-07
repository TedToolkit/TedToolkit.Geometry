// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the layout and cutter geometry in SolidCore's finger_joint.rs.

namespace TedToolkit.Geometry;

/// <summary>A planar face's outward direction and area for inferring the thickness axis of a plate.</summary>
/// <param name="Normal">The outward face normal.</param>
/// <param name="Area">The face area in squared model units.</param>
public readonly record struct FingerJointFaceSample(Vector3d Normal, double Area);

/// <summary>The portion of an overlap assigned to one plate in a finger joint.</summary>
/// <param name="Span">The coordinates along the joint line.</param>
/// <param name="RetainedByFirstPlate">Whether this interval retains material from the first plate.</param>
public readonly record struct FingerJointInterval(ParameterInterval Span, bool RetainedByFirstPlate);

/// <summary>Infers finger-joint directions and defines the alternating geometric cutter layout.</summary>
public static class FingerJointGeometry
{
    private const double MinimumSegment = 1e-6;
    private const double AngularSlack = 1e-6;

    /// <summary>Finds the unique direction with the greatest supported area on opposite sides of a plate.</summary>
    /// <param name="faces">The outward normals and areas of the planar faces. Invalid normals and nonfinite areas are ignored.</param>
    /// <returns>The selected unit direction, or null when no unique pair dominates.</returns>
    public static Vector3d? GetPlateAxis(ReadOnlySpan<FingerJointFaceSample> faces)
    {
        Span<FingerJointFaceSample> planar = faces.Length <= 64
            ? stackalloc FingerJointFaceSample[faces.Length] : new FingerJointFaceSample[faces.Length];
        var count = 0;
        foreach (var face in faces)
            if (double.IsFinite(face.Area) && face.Normal.TryNormalizeDirection(out var unit))
                planar[count++] = new(unit, face.Area);
        planar = planar[..count];

        Vector3d best = default;
        var bestScore = 0d;
        foreach (var face in planar)
        {
            var score = Score(face.Normal, planar);
            if (score >= bestScore)
                (best, bestScore) = (face.Normal, score);
        }
        if (!(bestScore > 0 && double.IsFinite(bestScore)))
            return null;
        foreach (var face in planar)
            if (Math.Abs(face.Normal.Dot(best)) < 1 - AngularSlack && Score(face.Normal, planar) >= bestScore * (1 - AngularSlack))
                return null;
        return best;

        static double Score(Vector3d axis, ReadOnlySpan<FingerJointFaceSample> samples)
        {
            var same = 0d;
            var opposite = 0d;
            foreach (var face in samples)
            {
                var dot = axis.Dot(face.Normal);
                if (dot > 1 - AngularSlack)
                    same += face.Area;
                else if (dot < -1 + AngularSlack)
                    opposite += face.Area;
            }
            return Math.Min(same, opposite);
        }
    }

    /// <summary>Gets the unit joint-line direction in the order of the two plate normals.</summary>
    /// <param name="firstNormal">The first normal.</param>
    /// <param name="secondNormal">The second normal.</param>
    /// <returns>The normalized cross product, or null for parallel or ill-conditioned directions.</returns>
    public static Vector3d? GetJointDirection(Vector3d firstNormal, Vector3d secondNormal)
    {
        var cross = firstNormal.Cross(secondNormal);
        return cross.TryGetLengthAndDirection(out var length, out var direction) && length > 1e-4 ? direction : null;
    }

    /// <summary>Creates a frame with X along the joint line and Y toward the plate normal.</summary>
    /// <param name="origin">The finite joint origin in model space.</param>
    /// <param name="line">The nonzero direction of the joint line.</param>
    /// <param name="normal">The nonzero plate normal, which may contain small skew along the joint line.</param>
    /// <param name="frame">The right-handed frame when the inputs define independent directions.</param>
    /// <returns>True when the frame could be constructed.</returns>
    public static bool TryCreateFrame(Point3d origin, Vector3d line, Vector3d normal, out Frame3d frame)
    {
        frame = default;
        return line.TryNormalizeDirection(out var x) && normal.TryNormalizeDirection(out var y) &&
            x.Cross(y).TryNormalizeDirection(out _) && Frame3d.TryCreateOrthonormal(origin, x, y, out frame);
    }

    /// <summary>Lays out an odd number of intervals, alternating first and second plate retention.</summary>
    /// <param name="span">The increasing finite interval of the plate overlap along the joint line.</param>
    /// <param name="fingerCount">The number of intervals retained by the second plate.</param>
    /// <param name="edgeOffset">The finite nonnegative length added to each of the first plate's end intervals.</param>
    /// <param name="clearance">The finite nonnegative total cutter expansion to check against each interior interval.</param>
    /// <returns>The complete partition, with the first plate retaining both ends.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The count, span, edge offset or clearance is invalid.</exception>
    /// <exception cref="ArithmeticException">A pattern boundary is below model-space resolution.</exception>
    public static FingerJointInterval[] CreatePattern(ParameterInterval span, int fingerCount, double edgeOffset = 0,
        double clearance = 0)
    {
        if (fingerCount < 0 || fingerCount > (Array.MaxLength - 1) / 2)
            throw new ArgumentOutOfRangeException(nameof(fingerCount));
        if (!(edgeOffset >= 0 && double.IsFinite(edgeOffset)))
            throw new ArgumentOutOfRangeException(nameof(edgeOffset));
        if (!(clearance >= 0 && double.IsFinite(clearance)))
            throw new ArgumentOutOfRangeException(nameof(clearance));
        var count = fingerCount * 2 + 1;
        var width = (span.Length - 2 * edgeOffset) / count;
        if (!(width > MinimumSegment && double.IsFinite(width) && double.IsFinite(span.Min) && double.IsFinite(span.Max)))
            throw new ArgumentOutOfRangeException(nameof(span), "The overlap remaining after the edge allowance is too short.");
        if (clearance >= width)
            throw new ArgumentOutOfRangeException(nameof(clearance), "Clearance must be less than an interior interval.");

        var result = new FingerJointInterval[count];
        var start = span.Min;
        for (var i = 0; i < count; i++)
        {
            var end = i + 1 == count ? span.Max : span.Min + edgeOffset + (i + 1) * width;
            if (!(start < end && end <= span.Max))
                throw new ArithmeticException("A pattern boundary is below model-space resolution.");
            result[i] = new(new(start, end), (i & 1) == 0);
            start = end;
        }
        return result;
    }

    /// <summary>Computes the axis-aligned cutter for one interval in its joint frame.</summary>
    /// <param name="interval">The interval to cut.</param>
    /// <param name="plate">The plate bounds in the joint frame. Y is the through-cut direction.</param>
    /// <param name="overlap">The overlap bounds in the same frame. Z controls the cutter depth.</param>
    /// <param name="clearance">The finite nonnegative total expansion in X and Z.</param>
    /// <returns>The cutter bounds, reaching past the plate on both sides along Y.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The resulting cutter dimensions or clearance are invalid.</exception>
    public static Bounds3d GetCutterBounds(FingerJointInterval interval, Bounds3d plate, Bounds3d overlap, double clearance = 0)
    {
        if (!(clearance >= 0 && double.IsFinite(clearance)))
            throw new ArgumentOutOfRangeException(nameof(clearance));
        var half = clearance * .5;
        var bounds = new Bounds3d(interval.Span.Min - half, plate.Min.Y - MinimumSegment, overlap.Min.Z - half,
            interval.Span.Max + half, plate.Max.Y + MinimumSegment, overlap.Max.Z + half);
        var size = bounds.Size;
        if (!(bounds.Min.IsFinite && bounds.Max.IsFinite && bounds.HasPositiveVolume &&
              double.IsFinite(size.X) && double.IsFinite(size.Y) && double.IsFinite(size.Z)))
            throw new ArgumentOutOfRangeException(nameof(interval), "The cutter dimensions must be positive and finite.");
        return bounds;
    }
}
