// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts contact_of, round_rows and rational_spine_parts in SolidCore's blend/fillet_exact/rational.rs.

using System.Diagnostics.CodeAnalysis;
using Polynomial = TedToolkit.Geometry.BernsteinSurfacePolynomial;
using Field = TedToolkit.Geometry.BernsteinSurfaceVector;

namespace TedToolkit.Geometry;

/// <summary>Represents a rational constant-radius round swept along its exact spine.</summary>
public sealed class RationalRoundPatch
{
    internal RationalRoundPatch(BSplineSurface surface, ExactRoundFaceLabel definition)
    {
        Surface = surface;
        Definition = definition;
    }

    /// <summary>Gets the spline with U in the spine's parameters and V running between the supports.</summary>
    public BSplineSurface Surface { get; }

    /// <summary>Gets the construction data with its leader map expressed in this patch's chart.</summary>
    public ExactRoundFaceLabel Definition { get; }

    /// <summary>Creates the contact curve on the first support in the spine's parameterization.</summary>
    /// <returns>The isocurve on the minimum V side of the patch.</returns>
    public BSplineCurve CreateFirstRail() => Surface.CreateIsoCurveAtV(Surface.DomainV.Start);

    /// <summary>Creates the contact curve on the second support in the spine's parameterization.</summary>
    /// <returns>The isocurve on the maximum V side of the patch.</returns>
    public BSplineCurve CreateSecondRail() => Surface.CreateIsoCurveAtV(Surface.DomainV.End);

    /// <summary>Creates an open B-rep sheet bounded by the contact rails and the ends of the round.</summary>
    /// <returns>A two-sided sheet with one face that retains the exact round definition and spline chart.</returns>
    /// <remarks>A closed strip shares its seam. An end certified to collapse is represented by a singular trim.</remarks>
    /// <exception cref="ArithmeticException">The boundary cannot be represented at the available precision.</exception>
    public Brep ToBrep() => BrepPrimitives.CreateSplineStripSheet(Surface, Definition);
}

public static partial class ExactRoundBuilder
{
    /// <summary>Builds a quadratic-section rational round from its supports and exact conic or nodal-quartic spine.</summary>
    /// <param name="definition">The signed supports, positive radius, classification and exact spine.</param>
    /// <param name="patch">The certified form on success. Its U axis retains the spine parameters and its V axis
    /// runs from the first contact to the second over the interval from zero to the larger of radius and classification tolerance.</param>
    /// <returns>True when the support classification and spine agree and a finite positive-weight form can be certified.</returns>
    /// <exception cref="ArgumentNullException">The definition is null.</exception>
    public static bool TryCreateRationalRound(ExactRoundFaceLabel definition, [NotNullWhen(true)] out RationalRoundPatch? patch)
    {
        ArgumentNullException.ThrowIfNull(definition);
        patch = null;
        var tolerance = definition.ClassificationTolerance;
        var radius = definition.Radius;
        if (definition.Class is not (ExactRoundClass.Conic or ExactRoundClass.ConicPair or ExactRoundClass.NodalQuartic) ||
            definition.Chamfer is not null || !(radius > 0 && double.IsFinite(radius) && tolerance > 0 && double.IsFinite(tolerance)) ||
            !definition.ClassificationCenter.IsFinite)
            return false;
        try
        {
            if (ReadRoundContact(definition.First) is not { } first || ReadRoundContact(definition.Second) is not { } second ||
                !(Math.Abs(Math.Abs(first.SignedOffset) - radius) <= tolerance &&
                  Math.Abs(Math.Abs(second.SignedOffset) - radius) <= tolerance) ||
                !TryReadCanalGeometry(definition, first, second, out var geometry))
                return false;
            return TryBuildCertifiedRationalRound(definition, geometry, out patch);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException)
        {
            return false;
        }
    }

    private static bool TryBuildCertifiedRationalRound(ExactRoundFaceLabel definition, CanalGeometry geometry,
        [NotNullWhen(true)] out RationalRoundPatch? patch)
    {
        patch = null;
        var radius = definition.Radius;
        var label = definition with { LeaderMap = new(0, 1, SurfaceParameterAxis.U) };
        if (!ExactCanalCertificate.LiesOnOffsets(geometry.Spine, geometry.First, geometry.Second) ||
            !TryBuildRationalStrip(geometry, radius, radius, circular: true, definition.ClassificationTolerance, out var surface) ||
            !ExactCanalCertificate.LiesOnCanal(surface, geometry.Spine, label.LeaderMap, radius))
            return false;
        patch = new(surface, label);
        return true;
    }

    private static bool TryBuildRationalStrip(CanalGeometry canal, double firstDistance, double secondDistance, bool circular, double tolerance,
        [NotNullWhen(true)] out BSplineSurface? surface)
    {
        surface = null;
        var ends = ExactCanalCertificate.SpanEnds(canal.Spine);
        if (ends.Length < 2 || !TryReadSpineAnchor(canal.Spine, out var origin))
            return false;

        var pieces = new List<RoundPiece>();
        for (var i = 1; i < ends.Length; i++)
            if (!BuildPieces(new(ends[i - 1], ends[i]), 0))
                return false;

        var degree = pieces.Max(piece => piece.Rows.Max(row => row.Degree));
        var columns = circular ? 3 : 2;
        var weights = new List<double>();
        var controls = new List<Point3d>();
        var knots = new List<double>(Enumerable.Repeat(ends[0], degree + 1));
        foreach (var piece in pieces)
        {
            var rows = Array.ConvertAll(piece.Rows, row => row.Elevate(degree));
            // Independent Bézier spans can have different projective scales at their shared endpoint.
            var prior = weights.Count - columns;
            var scale = prior < 0 ? 1d : weights[prior] / rows[0].Weight.Coefficients[0];
            for (var i = 0; i <= degree; i++)
            {
                for (var j = 0; j < rows.Length; j++)
                {
                    var weight = rows[j].Weight.Coefficients[i];
                    var point = origin.Along(new(rows[j].Point.X.Coefficients[i], rows[j].Point.Y.Coefficients[i],
                        rows[j].Point.Z.Coefficients[i]), 1d / weight);
                    var scaled = weight * scale;
                    if (!(scaled > 0 && double.IsFinite(scaled)) || !point.IsFinite)
                        return false;
                    if (i == 0 && prior >= 0)
                    {
                        if (point.OffsetFrom(controls[prior + j]).Length > tolerance ||
                            Math.Abs(scaled - weights[prior + j]) > CertifiedGeometry.Gamma(128) * weights[prior + j])
                            return false;
                    }
                    else
                    {
                        controls.Add(point);
                        weights.Add(scaled);
                    }
                }
            }
            knots.AddRange(Enumerable.Repeat(piece.End, piece.End == ends[^1] ? degree + 1 : degree));
        }

        var low = weights.Min();
        var high = weights.Max();
        if (!(high / low <= 1e4))
            return false;
        var weightScale = Math.Sqrt(high / low);
        for (var i = 0; i < weights.Count; i++)
            weights[i] = weights[i] / high * weightScale;
        var width = Math.Max(secondDistance, tolerance);
        double[] sectionKnots = circular ? [0, 0, 0, width, width, width] : [0, 0, width, width];
        surface = new(degree, columns - 1, controls.ToArray(), knots.ToArray(), sectionKnots, weights.ToArray());
        return true;

        bool BuildPieces(ParameterInterval range, int depth)
        {
            var spine = canal.Spine.Extract(range);
            var row = ReadBezierSpine(spine, origin);
            var first = ReadCanalContact(canal.First, canal.FirstContact, row, origin, firstDistance);
            var second = ReadCanalContact(canal.Second, canal.SecondContact, row, origin, secondDistance);
            var orderSwapped = circular && first.IsCone && !second.IsCone;
            var rows = circular
                ? orderSwapped ? BuildRoundRows(second, first, row, firstDistance) : BuildRoundRows(first, second, row, firstDistance)
                : [ChordRail(first, row.Weight), ChordRail(second, row.Weight)];
            if (row.Weight.CoefficientBounds.Minimum > 0 && rows.All(candidate => candidate.Weight.CoefficientBounds.Minimum > 0))
            {
                if (orderSwapped)
                    Array.Reverse(rows);
                pieces.Add(new(range.Max, rows));
                return true;
            }
            var half = range.Min + (range.Max - range.Min) * .5;
            return depth < 6 && range.Min < half && half < range.Max &&
                BuildPieces(new(range.Min, half), depth + 1) && BuildPieces(new(half, range.Max), depth + 1);
        }

        static RoundRow ChordRail(RoundContact contact, Polynomial weight) =>
            new(contact.Foot, contact.IsCone ? weight.Multiply(contact.Weight) : weight);
    }

    private static bool TryReadSpineAnchor(HomogeneousBSplineCurve spine, out Point3d anchor)
    {
        var first = spine.ControlPoints[0];
        anchor = first.Numerator.Divide(first.Weight).AsPoint();
        return anchor.IsFinite;
    }

    private static RoundRow ReadBezierSpine(HomogeneousBSplineCurve spine, Point3d anchor)
    {
        var controls = spine.ControlPoints;
        var x = new double[controls.Length];
        var y = new double[x.Length];
        var z = new double[x.Length];
        var w = new double[x.Length];
        var shift = anchor.OffsetFrom(default);
        var maximum = 0d;
        foreach (var control in controls)
            maximum = Math.Max(maximum, Math.Abs(control.Weight));
        if (!(maximum > 0))
            throw new ArithmeticException("The spine segment has no nonzero weight.");
        for (var i = 0; i < x.Length; i++)
        {
            w[i] = controls[i].Weight / maximum;
            var point = controls[i].Numerator.Divide(maximum).Subtract(shift.Scale(w[i]));
            (x[i], y[i], z[i]) = (point.X, point.Y, point.Z);
        }
        Polynomial Poly(double[] values) => new(spine.Degree, 0, values.AsSpan());
        return new(new(Poly(x), Poly(y), Poly(z)), Poly(w));
    }

    private static RoundContact ReadCanalContact(CanalQuadric quadric, int contact, RoundRow spine, Point3d origin, double radius)
    {
        if (quadric.Kind == BlendSupportKind.Plane)
        {
            var direction = Constant(quadric.Axis.Scale(contact));
            var foot = Add(spine.Point, direction.Multiply(spine.Weight), radius);
            return new(direction, Polynomial.Constant(1), foot, false);
        }
        var delta = spine.Point.Subtract(Constant(quadric.Origin.OffsetFrom(origin)).Multiply(spine.Weight));
        var height = delta.Dot(Constant(quadric.Axis));
        var axial = Constant(quadric.Axis).Multiply(height);
        var transverse = delta.Subtract(axial);
        if (quadric.Kind != BlendSupportKind.Cone)
        {
            var normal = Scale(quadric.Kind == BlendSupportKind.Sphere ? delta : transverse, contact / quadric.Radius);
            return new(normal, spine.Weight, Add(spine.Point, normal, radius), false);
        }
        var (sine, cosine) = Math.SinCos(quadric.Angle);
        var numerator = Scale(Add(Scale(transverse, cosine * cosine), axial, -sine * sine), contact);
        var denominator = height.Scale(sine);
        return new(numerator, denominator, Add(spine.Point.Multiply(denominator), numerator.Multiply(spine.Weight), radius), true);
    }

    private static RoundRow[] BuildRoundRows(RoundContact a, RoundContact b, RoundRow spine, double radius)
    {
        var product = a.Weight.Multiply(b.Weight);
        var sum = product.Add(a.Direction.Dot(b.Direction));
        var middleOffset = Add(a.Direction.Multiply(b.Weight), b.Direction.Multiply(a.Weight), 1).Multiply(spine.Weight.Scale(radius));
        var middle = Add(spine.Point.Multiply(sum), middleOffset, 1);
        var baseWeight = a.IsCone ? spine.Weight.Multiply(a.Weight) : spine.Weight;
        var last = a.IsCone ? a.Weight.Multiply(a.Weight) : b.IsCone ? a.Weight : product;
        return
        [
            new(a.Foot.Multiply(sum.Scale(2)), sum.Multiply(baseWeight).Scale(2)),
            new(a.IsCone ? middle.Multiply(a.Weight) : middle, sum.Multiply(baseWeight)),
            new(b.Foot.Multiply(last), product.Multiply(baseWeight)),
        ];
    }

    private static Field Constant(Vector3d value) => new(Polynomial.Constant(value.X), Polynomial.Constant(value.Y), Polynomial.Constant(value.Z));
    private static Field Scale(Field value, double factor) => new(value.X.Scale(factor), value.Y.Scale(factor), value.Z.Scale(factor));
    private static Field Add(Field a, Field b, double factor) =>
        new(a.X.AddScaled(b.X, factor), a.Y.AddScaled(b.Y, factor), a.Z.AddScaled(b.Z, factor));

    private readonly record struct RoundContact(Field Direction, Polynomial Weight, Field Foot, bool IsCone);
    private readonly record struct RoundPiece(double End, RoundRow[] Rows);
    private readonly record struct RoundRow(Field Point, Polynomial Weight)
    {
        internal int Degree => Math.Max(Math.Max(Point.X.DegreeU, Point.Y.DegreeU), Math.Max(Point.Z.DegreeU, Weight.DegreeU));

        internal RoundRow Elevate(int degree) => new(new(Point.X.ElevateDegree(degree, 0), Point.Y.ElevateDegree(degree, 0),
            Point.Z.ElevateDegree(degree, 0)), Weight.ElevateDegree(degree, 0));
    }
}
