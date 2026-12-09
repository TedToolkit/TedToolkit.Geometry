// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-convert/src/brep.rs::to_kernel_with_bare_uses and the cylinder ruling in eval/pcurve.rs.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert;

public static partial class BrepConverter
{
    /// <summary>Reconstructs selected UV trims on planar faces or at certified cylindrical boundary rulings.</summary>
    /// <param name="record">The complete B-rep whose selected trims contain placeholders in the edge intervals.</param>
    /// <param name="bareUses">Distinct edge occurrences in ascending face, loop, and trim index order.</param>
    /// <param name="recovered">The record with the reconstructed trims on success, or <see langword="null"/> on refusal.</param>
    /// <param name="tolerance">The finite positive model-space lift tolerance, at most 1000 model units.</param>
    /// <returns>True when every selected occurrence can be reconstructed in its retained chart.</returns>
    /// <remarks>
    /// Planar occurrences follow <see cref="TryRecoverBarePlanarUses"/>.
    /// A cylindrical occurrence needs a straight edge, a clamped affine boundary ruling in the authored
    /// cylinder spline, and two unselected neighboring trims identifying its endpoints in that same chart.
    /// The recovered UV curve uses the edge's increasing parameter interval and its original traversal flag.
    /// The spatial and topological tables and all unselected trims are retained.
    /// </remarks>
    /// <exception cref="ArgumentNullException"><paramref name="record"/> is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="tolerance"/> is outside its supported range.</exception>
    /// <exception cref="ArgumentException">Strict topology validation fails, or a selected occurrence is invalid or out of order.</exception>
    public static bool TryRecoverBareUses(BrepRecord record, ReadOnlySpan<EdgeUseReferenceRecord> bareUses,
        [NotNullWhen(true)] out BrepRecord? recovered, double tolerance = 1e-7) =>
        TryRecoverBareUsesCore(record, bareUses, out recovered, tolerance, includeCylinders: true);

    private static bool TryRecoverBareCylinderRuling(BrepRecord record, FaceRecord face, EdgeRecord edge,
        ImmutableArray<TrimRecord> trims, EdgeUseReferenceRecord use, HashSet<(int Face, int Loop, int Trim)> selected,
        double tolerance, [NotNullWhen(true)] out BSplineCurve2d? curve)
    {
        curve = null;
        if (face.SurfaceLabel is not CylinderSurfaceRecord cylinder || face.Surface is not { } form ||
            face.ProceduralBlend is not null || face.ScrewSweep is not null || face.Draft is not null ||
            trims.Length < 3)
            return false;

        var before = (use.TrimIndex + trims.Length - 1) % trims.Length;
        var after = (use.TrimIndex + 1) % trims.Length;
        if (selected.Contains((use.Face, use.LoopIndex, before)) || selected.Contains((use.Face, use.LoopIndex, after)))
            return false;

        try
        {
            if (!TryReadNeighborEnd(record, trims[before], end: true, out var start) ||
                !TryReadNeighborEnd(record, trims[after], end: false, out var end))
                return false;
            if (use.IsUpper)
                (start, end) = (end, start);

            var fixedU = start.X == end.X && start.Y != end.Y;
            if (!fixedU && !(start.Y == end.Y && start.X != end.X))
                return false;
            if ((fixedU ? form.DegreeU : form.DegreeV) != 2 || (fixedU ? form.DegreeV : form.DegreeU) != 1 ||
                (fixedU ? form.KnotsU.Length : form.KnotsV.Length) > 12 ||
                (fixedU ? form.KnotsV.Length : form.KnotsU.Length) != 4)
                return false;

            var surface = SurfaceConverter.ReadSpline(form);
            var chart = surface.ActiveSurfaceBounds;
            var modeled = face.ModeledDomain is { } domain
                ? new Bounds2d(domain.UStart, domain.VStart, domain.UEnd, domain.VEnd) : chart;
            var station = fixedU ? start.X : start.Y;
            var fixedKnots = fixedU ? surface.KnotsU : surface.KnotsV;
            var first = fixedU ? start.Y : start.X;
            var last = fixedU ? end.Y : end.X;
            if (!chart.Contains(start) || !chart.Contains(end) || !modeled.Contains(start) || !modeled.Contains(end) ||
                !IsClampedRulingSide(fixedKnots, station) ||
                !surface.LiesOnAnalyticSupport(SurfaceConverter.ToKernel(cylinder)))
                return false;

            var spatial = ReadEdge(edge);
            var source = spatial.Curve switch
            {
                LineSegment3d line when line.Start != line.End => line.ToBSplineCurve(),
                BSplineCurve spline when IsAffineRuling(spline) => spline,
                HomogeneousBSplineCurve spline when spline.Degree == 1 && spline.ControlPoints is [var a, var b] &&
                    a.Weight > 0 && a.Weight == b.Weight && a != b => spatial.Curve,
                _ => null,
            };
            if (source is null)
                return false;

            // A clamped outer side reads the original two axial controls from the stored chart.
            // Equal weights make that rail affine in its stored varying parameter.
            var rail = fixedU ? surface.CreateIsoCurveAtU(station) : surface.CreateIsoCurveAtV(station);
            var liftRange = new ParameterInterval(first, last);
            if (!IsAffineRuling(rail) || !(spatial.Interval.Length > 0 && double.IsFinite(spatial.Interval.Length)) ||
                !source.TryBoundCorrespondenceGap(spatial.Interval, rail, liftRange, out var gap, reverseSecond: first > last) ||
                !(gap <= tolerance / 2))
                return false;

            var (t0, t1) = (spatial.Interval.Min, spatial.Interval.Max);
            curve = new(1, [start, end], [t0, t0, t1, t1]);
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool TryReadNeighborEnd(BrepRecord record, TrimRecord trim, bool end, out Point2d uv)
    {
        uv = default;
        if (trim.Edge is not int id)
            return false;
        var edge = record.Edges[id];
        var source = ReadTrim(trim).ParameterCurve;
        if (!(source.DomainStart <= edge.Start && edge.Start < edge.End && edge.End <= source.DomainEnd))
            return false;
        var point = trim.IsReversed == end
            ? source.Evaluate(edge.Start, SplineKnotSide.Right)
            : source.Evaluate(edge.End, SplineKnotSide.Left);
        if (!point.IsFinite || point.Z != 0)
            return false;
        uv = new(point.X, point.Y);
        return true;
    }

    private static bool IsClampedRulingSide(ReadOnlySpan<double> knots, double side) =>
        knots[0] == side && knots[1] == side && knots[2] == side ||
        knots[^1] == side && knots[^2] == side && knots[^3] == side;

    private static bool IsAffineRuling(BSplineCurve curve) =>
        curve.Degree == 1 && curve.IsClamped && curve.ControlPoints is [var first, var last] && first != last &&
        (curve.Weights.IsEmpty || curve.Weights is [var a, var b] && a > 0 && a == b);
}
