// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the Hermite rows and retained definition in sweep/section_blend.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>The conditions held at an end of a multi-section blend.</summary>
public enum SectionBlendContinuity
{
    /// <summary>Position.</summary>
    G0,
    /// <summary>Position and tangent direction.</summary>
    G1,
    /// <summary>Also curvature.</summary>
    G2,
    /// <summary>Also the arc-length derivative of curvature.</summary>
    G3,
}

/// <summary>A station on a section the blend interpolates.</summary>
/// <param name="Position">The point on the section.</param>
/// <param name="Leave">The direction from this boundary into the blend. Its length is ignored.</param>
/// <param name="Curvature">The curvature vector along that direction.</param>
/// <param name="CurvatureChange">The arc-length derivative of the curvature vector.</param>
public readonly record struct SectionBlendFrame(Point3d Position, Vector3d Leave = default, Vector3d Curvature = default,
    Vector3d CurvatureChange = default);

/// <summary>The conditions to hold at one boundary of the blend.</summary>
/// <param name="Continuity">The requested geometric continuity.</param>
/// <param name="Crown">The adjustment to the departure speed, in the interval [-0.9, 3]. Zero gives one third of the section chord.</param>
public readonly record struct SectionBlendEnd(SectionBlendContinuity Continuity, double Crown = 0);

/// <summary>The authored sections and motions that regenerate a multi-section blend.</summary>
/// <param name="Sections">Two through fifty ordered sections, each with the same count of two through 257 stations.</param>
/// <param name="Start">The conditions at the first section.</param>
/// <param name="End">The conditions at the last section. Its frame directions point back into the blend.</param>
/// <param name="Motions">The affine maps replayed after constructing the net, in application order.</param>
public sealed record SectionBlendDefinition(ImmutableArray<ImmutableArray<SectionBlendFrame>> Sections,
    SectionBlendEnd Start = default, SectionBlendEnd End = default, ImmutableArray<Transform3d> Motions = default) : IBrepFaceLabel
{
    internal const int MaximumSections = 50;
    internal const int MaximumStations = 257;

    /// <summary>Constructs the polynomial spline and applies each recorded motion.</summary>
    /// <returns>The rebuilt surface. U runs through sections and V through stations.</returns>
    /// <remarks>Each station lies on its section. Interior sections hold C2 across the joint with three sections
    /// and C3 with four or more. Conditions between stations follow the common spline interpolants.</remarks>
    /// <exception cref="ArgumentException">The station counts, frame values, end conditions, or motions are invalid.</exception>
    /// <exception cref="ArithmeticException">The control net cannot be represented at the available precision.</exception>
    public BSplineSurface Rebuild()
    {
        if (Sections.IsDefault || Sections.Length is < 2 or > MaximumSections)
            throw new ArgumentException("A blend requires two through fifty ordered sections.", nameof(Sections));
        var stationCount = Sections[0].IsDefault ? 0 : Sections[0].Length;
        if (stationCount is < 2 or > MaximumStations || Sections.Any(section => section.IsDefault || section.Length != stationCount))
            throw new ArgumentException("Every section must have the same count of two through 257 stations.", nameof(Sections));
        var startConditions = EndConditions(Start, nameof(Start));
        var endConditions = EndConditions(End, nameof(End));
        for (var i = 0; i < Sections.Length; i++)
            for (var j = 0; j < stationCount; j++)
            {
                var frame = Sections[i][j];
                if (!frame.Position.IsFinite || !frame.Leave.IsFinite || !frame.Curvature.IsFinite || !frame.CurvatureChange.IsFinite)
                    throw new ArgumentException("Section frames must have finite components.", nameof(Sections));
                if (i > 0 && frame.Position == Sections[i - 1][j].Position)
                    throw new ArgumentException("Adjacent sections must be separate at every corresponding station.", nameof(Sections));
            }

        var last = Sections.Length - 1;
        var step = 1d / last;
        var conditions = new int[Sections.Length];
        Array.Fill(conditions, Sections.Length == 3 ? 3 : 4);
        conditions[0] = startConditions;
        conditions[^1] = endConditions;
        var degreeU = 1;
        for (var i = 0; i < last; i++)
            degreeU = Math.Max(degreeU, conditions[i] + conditions[i + 1] - 1);

        var derivatives = new SectionDerivatives[Sections.Length, stationCount];
        for (var i = 0; i < Sections.Length; i++)
            for (var j = 0; j < stationCount; j++)
                derivatives[i, j] = i == 0 || i == last
                    ? ReadEndDerivatives(i, j, step, conditions[i])
                    : ReadInteriorDerivatives(i, j, step, conditions[i]);

        var degreeV = Math.Min(3, stationCount - 1);
        var parameters = Enumerable.Range(0, stationCount).Select(i => i / (stationCount - 1d)).ToArray();
        var ku = new double[last * degreeU + degreeU + 2];
        for (var i = 1; i < last; i++)
            Array.Fill(ku, i * step, i * degreeU + 1, degreeU);
        Array.Fill(ku, 1, last * degreeU + 1, degreeU + 1);
        var kv = BSplineCurve.AverageInterpolationKnots(parameters, degreeV, 0, 0);
        var controls = new Point3d[(last * degreeU + 1) * stationCount];
        Span<Point3d> rows = stackalloc Point3d[8];
        for (var span = 0; span < last; span++)
        {
            var left = conditions[span];
            var right = conditions[span + 1];
            var degree = left + right - 1;
            var spanRows = new Point3d[degreeU + 1][];
            for (var k = 0; k < spanRows.Length; k++)
                spanRows[k] = new Point3d[stationCount];
            for (var j = 0; j < stationCount; j++)
            {
                WriteEndRows(rows, Sections[span][j].Position, derivatives[span, j], left, degree, step, false);
                WriteEndRows(rows, Sections[span + 1][j].Position, derivatives[span + 1, j], right, degree, step, true);
                for (var m = degree; m < degreeU; m++)
                {
                    rows[m + 1] = rows[m];
                    for (var k = m; k > 0; k--)
                        rows[k] = rows[k].Along(rows[k - 1].OffsetFrom(rows[k]), k / (m + 1d));
                }
                for (var k = 0; k <= degreeU; k++)
                    spanRows[k][j] = rows[k];
            }
            for (var k = span == 0 ? 0 : 1; k <= degreeU; k++)
            {
                var row = BSplineCurve.Interpolate(spanRows[k], parameters, degreeV);
                row.ControlPoints.CopyTo(controls.AsSpan((span * degreeU + k) * stationCount, stationCount));
            }
        }

        var surface = new BSplineSurface(degreeU, degreeV, controls, ku, kv);
        if (!Motions.IsDefault)
            foreach (var motion in Motions)
                surface = surface.Transform(motion);
        return surface;
    }

    /// <summary>Certifies a spline against the rebuilt definition, allowing swaps and reversals of its axes.</summary>
    /// <param name="surface">The authored spline form.</param>
    /// <returns>Zero when an orientation has identical knots, controls, and weights.</returns>
    /// <exception cref="ArgumentException">The spline differs from its definition or the definition is invalid.</exception>
    public double CertifyForm(BSplineSurface surface)
    {
        ArgumentNullException.ThrowIfNull(surface);
        var rebuilt = Rebuild();
        for (var variant = 0; variant < 8; variant++)
        {
            var candidate = (variant & 1) != 0 ? rebuilt.SwapUV() : rebuilt;
            if ((variant & 2) != 0)
                candidate = candidate.ReverseU();
            if ((variant & 4) != 0)
                candidate = candidate.ReverseV();
            if (candidate.DegreeU == surface.DegreeU && candidate.DegreeV == surface.DegreeV &&
                candidate.KnotsU.SequenceEqual(surface.KnotsU) && candidate.KnotsV.SequenceEqual(surface.KnotsV) &&
                candidate.ControlPoints.SequenceEqual(surface.ControlPoints) && candidate.Weights.SequenceEqual(surface.Weights))
                return 0;
        }
        throw new ArgumentException("The stored spline does not match its section blend definition.", nameof(surface));
    }

    internal SectionBlendDefinition Follow(Transform3d transform) =>
        this with { Motions = (Motions.IsDefault ? ImmutableArray<Transform3d>.Empty : Motions).Add(transform.WithAffineExtension()) };

    private static int EndConditions(SectionBlendEnd end, string name)
    {
        if (end.Continuity is < SectionBlendContinuity.G0 or > SectionBlendContinuity.G3 || !(end.Crown is >= -.9 and <= 3))
            throw new ArgumentOutOfRangeException(name, "The end requires G0 through G3 and a crown between -0.9 and 3.");
        return (int)end.Continuity + 1;
    }

    private SectionDerivatives ReadEndDerivatives(int section, int station, double step, int conditions)
    {
        if (conditions == 1)
            return default;
        var first = section == 0;
        var frame = Sections[section][station];
        var other = Sections[section + (first ? 1 : -1)][station].Position;
        var crown = first ? Start.Crown : End.Crown;
        if (!frame.Leave.TryNormalizeDirection(out var tangent))
            throw new ArgumentException("An end that holds a tangent must have a nonzero leave direction.", nameof(Sections));
        var speed = frame.Position.OffsetFrom(other).Length / 3 * (1 + crown) / step;
        var firstDerivative = tangent.Scale(first ? speed : -speed);
        var second = conditions >= 3 ? frame.Curvature.Scale(speed * speed) : default;
        var third = default(Vector3d);
        if (conditions == 4)
        {
            // Only the component normal to the tangent constrains the change of curvature.
            var tangential = second.Dot(tangent);
            var across = second.Subtract(tangent.Scale(tangential));
            var raw = frame.CurvatureChange.Scale(speed * speed * speed).Add(across.Scale(3 * tangential / speed));
            third = raw.Subtract(tangent.Scale(raw.Dot(tangent))).Scale(first ? 1 : -1);
        }
        return FiniteDerivatives(firstDerivative, second, third);
    }

    private SectionDerivatives ReadInteriorDerivatives(int section, int station, double step, int conditions)
    {
        var (a, b, c) = (Point(section - 1), Point(section), Point(section + 1));
        var previous = b.OffsetFrom(a);
        var next = c.OffsetFrom(b);
        var third = default(Vector3d);
        if (conditions == 4)
        {
            var scale = step * step * step;
            if (section == 1)
                third = Point(section + 2).OffsetFrom(c).Subtract(next.Scale(2)).Add(previous).Divide(scale);
            else if (section == Sections.Length - 2)
                third = next.Subtract(previous.Scale(2)).Add(a.OffsetFrom(Point(section - 2))).Divide(scale);
            else
                third = Point(section + 2).OffsetFrom(c).Subtract(next).Subtract(previous)
                    .Add(a.OffsetFrom(Point(section - 2))).Divide(2 * scale);
        }
        return FiniteDerivatives(next.Add(previous).Divide(2 * step), next.Subtract(previous).Divide(step * step), third);

        Point3d Point(int index) => Sections[index][station].Position;
    }

    private static SectionDerivatives FiniteDerivatives(Vector3d first, Vector3d second, Vector3d third) =>
        first.IsFinite && second.IsFinite && third.IsFinite ? new(first, second, third) :
            throw new ArithmeticException("The section derivatives exceed the finite coordinate range.");

    private static void WriteEndRows(Span<Point3d> rows, Point3d origin, SectionDerivatives d, int conditions,
        int degree, double step, bool backwards)
    {
        var index = backwards ? degree : 0;
        var sign = backwards ? -1 : 1;
        rows[index] = origin;
        if (conditions < 2)
            return;
        var first = d.First.Scale(sign * step / degree);
        rows[index + sign] = origin.Along(first, 1);
        if (conditions < 3)
            return;
        var second = d.Second.Scale(step * step / (degree * (degree - 1d)));
        rows[index + 2 * sign] = origin.Along(first, 2).Along(second, 1);
        if (conditions == 4)
            rows[index + 3 * sign] = origin.Along(first, 3).Along(second, 3)
                .Along(d.Third, sign * step * step * step / (degree * (degree - 1d) * (degree - 2d)));
    }

    private readonly record struct SectionDerivatives(Vector3d First, Vector3d Second, Vector3d Third);
}
