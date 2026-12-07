// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts blend/identify_fillet.rs::test_for_fillet_cross_section.

namespace TedToolkit.Geometry;

/// <summary>The shape of a candidate fillet rib.</summary>
public enum FilletSectionKind
{
    /// <summary>A circular section represented by a rational spline.</summary>
    Circular = 0,
    /// <summary>A nonrational spline within the sampled circle tolerance.</summary>
    ApproximatelyCircular = 1,
    /// <summary>A line with uniform parameter speed.</summary>
    Linear = 2,
    /// <summary>A section agreeing with the cubic endpoint interpolant.</summary>
    G1 = 3,
    /// <summary>A section agreeing with the quintic endpoint interpolant.</summary>
    G2 = 4,
    /// <summary>A section agreeing with the degree-seven endpoint interpolant.</summary>
    G3 = 5,
    /// <summary>The face has two eligible rails but its surface ribs have no common recognized shape.</summary>
    Other = 6,
    /// <summary>A rib collapsed to a point.</summary>
    Degenerate = 10,
}

/// <summary>The sampled classification and measures of a spline rib.</summary>
/// <param name="Kind">The first supported shape, or null if the rib could not be identified.</param>
/// <param name="ChordLength">The endpoint distance, or null for a point rib.</param>
/// <param name="CircleRadius">The measured arc or compatible endpoint-tangent circle radius, when available.</param>
public readonly record struct FilletSectionRecognition(FilletSectionKind? Kind, double? ChordLength, double? CircleRadius);

public sealed partial class BSplineCurve
{
    /// <summary>Tests this spline as the rib of a fillet or chamfer.</summary>
    /// <param name="tolerance">The finite positive model-space tolerance.</param>
    /// <param name="cancellationToken">Cancels between the shape comparisons.</param>
    /// <returns>The first recognized shape, the chord, and any circular radius witness.</returns>
    /// <remarks>Circle and blend fitting use ten samples. The result describes the sampled rib and is
    /// suitable for recognition of imported geometry.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is nonpositive or nonfinite.</exception>
    /// <exception cref="ArithmeticException">The source curve or a comparison exceeds double precision.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public FilletSectionRecognition RecognizeFilletSection(double tolerance = Brep.DefaultTolerance,
        CancellationToken cancellationToken = default)
    {
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        cancellationToken.ThrowIfCancellationRequested();
        var bounds = Bounds3d.Empty;
        foreach (var control in _controlPoints)
            bounds = bounds.Include(control);
        if (bounds.Size.Length < Line3d.EffectiveZero)
            return new(FilletSectionKind.Degenerate, null, null);

        Span<Vector3d> start = stackalloc Vector3d[3];
        Span<Vector3d> end = stackalloc Vector3d[3];
        var first = EvaluateDerivatives(DomainStart, start, SplineKnotSide.Right);
        var last = EvaluateDerivatives(DomainEnd, end, SplineKnotSide.Left);
        var chord = last.OffsetFrom(first).Length;
        if (!double.IsFinite(chord))
            throw new ArithmeticException("The fillet rib chord exceeds double precision.");
        var domain = new ParameterInterval(DomainStart, DomainEnd);
        const int sampleCount = 10;
        if (chord >= tolerance && IsUniformLine(first, last, domain, tolerance, sampleCount))
            return new(FilletSectionKind.Linear, chord, null);
        if (this.TryRecognizeCircularArc(tolerance, out var arc, sampleCount))
            return new(_weights.Length == 0 ? FilletSectionKind.ApproximatelyCircular : FilletSectionKind.Circular, chord, arc.Circle.Radius);

        var radius = ReadEndpointCircleRadius(first, start[0], last, end[0]);
        var middle = Evaluate(domain.Midpoint);
        for (var order = 1; order <= 3; order++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var blend = InterpolateFilletEnds(first, start[..order], last, end[..order]);
            if (middle.OffsetFrom(blend.Evaluate(.5)).Length < tolerance &&
                this.EstimateMaximumGapTo(blend, options: new(SampleCount: sampleCount, StopAbove: tolerance)).Distance < tolerance)
                return new((FilletSectionKind)(order + 2), chord, radius);
        }
        return new(null, chord, radius);
    }

    private bool IsUniformLine(Point3d first, Point3d last, ParameterInterval domain, double tolerance, int sampleCount)
    {
        var chord = last.OffsetFrom(first);
        if (_weights.Length == 0 && _controlPoints.Length == 2)
            return true;
        if (_weights.Length == 0 && Degree == _controlPoints.Length - 1)
        {
            var standardControlStep = _controlPoints[^1].OffsetFrom(_controlPoints[0]).Divide(Degree);
            var evenlySpaced = true;
            for (var i = 1; i < _controlPoints.Length; i++)
                evenlySpaced &= _controlPoints[i].OffsetFrom(_controlPoints[i - 1]).Subtract(standardControlStep).Length <= tolerance;
            if (evenlySpaced)
                return true;
        }
        if (!chord.TryNormalizeDirection(out var direction))
            return false;
        var step = chord.Divide(sampleCount - 1);
        var previous = first;
        for (var i = 1; i < sampleCount; i++)
        {
            var station = domain.Evaluate(i / (sampleCount - 1d));
            var sample = EvaluateJet(station, i == sampleCount - 1 ? SplineKnotSide.Left : SplineKnotSide.Right);
            if (sample.Position.OffsetFrom(previous).Subtract(step).Length > tolerance ||
                !sample.FirstDerivative.TryNormalizeDirection(out var tangent) ||
                Math.Abs(tangent.Dot(direction)) < Math.Cos(Math.PI / 180))
                return false;
            previous = sample.Position;
        }
        return true;
    }

    private static double? ReadEndpointCircleRadius(Point3d first, Vector3d start, Point3d last, Vector3d end)
    {
        var chord = last.OffsetFrom(first);
        var normal = start.Cross(end);
        if (!(normal.Length >= Line3d.EffectiveZero) || !normal.Cross(start).TryNormalizeDirection(out var toward) ||
            !end.TryNormalizeDirection(out var endDirection) || !chord.TryGetLengthAndDirection(out var length, out var chordDirection))
            return null;
        var projection = toward.Dot(chordDirection);
        if (projection < 0)
            (toward, projection) = (toward.Scale(-1), -projection);
        var radius = length / (2 * projection);
        if (!(radius >= Line3d.EffectiveZero && double.IsFinite(radius)) ||
            !chord.Subtract(toward.Scale(radius)).TryNormalizeDirection(out var endRadial) ||
            Math.Abs(endRadial.Dot(endDirection)) > Math.Sin(Math.PI / 180))
            return null;
        return radius;
    }

    private static BSplineCurve InterpolateFilletEnds(Point3d first, ReadOnlySpan<Vector3d> start, Point3d last, ReadOnlySpan<Vector3d> end)
    {
        var degree = 1 + 2 * start.Length;
        Span<Point3d> points = stackalloc Point3d[degree + 1];
        FillEnd(points[..(start.Length + 1)], first, start, reverse: false, degree);
        FillEnd(points[(start.Length + 1)..], last, end, reverse: true, degree);
        points[(start.Length + 1)..].Reverse();
        Span<double> knots = stackalloc double[2 * (degree + 1)];
        knots[..(degree + 1)].Clear();
        knots[(degree + 1)..].Fill(1);
        return new(degree, points, knots);

        static void FillEnd(Span<Point3d> controls, Point3d point, ReadOnlySpan<Vector3d> derivatives, bool reverse, int degree)
        {
            controls[0] = point;
            Span<Vector3d> differences = stackalloc Vector3d[4];
            var multiplier = 1d;
            for (var i = 1; i < controls.Length; i++)
            {
                multiplier *= degree - i + 1;
                differences[i] = derivatives[i - 1].Scale(reverse && i % 2 != 0 ? -1 / multiplier : 1 / multiplier);
                for (var j = i - 1; j >= 1; j--)
                    differences[j] = differences[j].Add(differences[j + 1]);
                controls[i] = controls[i - 1].Along(differences[1], 1);
                if (!controls[i].IsFinite)
                    throw new ArithmeticException("A fillet interpolant control point is nonfinite.");
            }
        }
    }
}
