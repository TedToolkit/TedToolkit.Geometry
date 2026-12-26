// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts surface_cvs/edit.rs::edit_faces, groups, share_knots, agree_corners and held_kept.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Refits a set of polynomial surface charts with common control rows along designated edges.</summary>
    /// <param name="patches">One plan per patch, in ascending face index order.</param>
    /// <param name="joins">Oriented pairs of whole sides, in edge order. Each side can participate once.</param>
    /// <param name="maximumDeviation">Finite positive maximum allowed deviation on every chart.</param>
    /// <param name="cancellationToken">Cancels planning, fitting and certification.</param>
    /// <returns>Surfaces and certified bounds in input order. When a bound exceeds the tolerance,
    /// the surface array is null and the bounds of the final proposed charts are returned.</returns>
    /// <remarks>The caller identifies the connections. Opposite sides can form a same-patch seam.
    /// A held row supplies its exact knots to linked directions. Its corners take priority over
    /// free corners. Each shared row is copied after corner agreement and every bound is computed
    /// on those final controls. Sample grids and certificate controls are budgeted separately,
    /// each at 1,048,576 per patch and 4,194,304 over the selection. The result describes chart
    /// geometry only. Body trims, material and seam continuity require topology checks.</remarks>
    /// <exception cref="ArgumentException">The selection, basis, tolerance, association or work budget is invalid.</exception>
    /// <exception cref="NotSupportedException">Linked spline spaces or fixed boundary controls are incompatible.</exception>
    /// <exception cref="ArithmeticException">A fit or bound exceeds the finite range.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static (BSplineSurface[]? Surfaces, double[] DeviationBounds) RefitSharedPatches(
        ReadOnlySpan<SplinePatchRefitPlan> patches, ReadOnlySpan<SplinePatchRefitJoin> joins, double maximumDeviation,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        RequireRefitTolerance(maximumDeviation);
        if (patches.IsEmpty || joins.Length > 2L * patches.Length)
            throw new ArgumentException("Select at least one patch and pair each side at most once.");
        long samples = 0;
        foreach (var p in patches)
        {
            cancellationToken.ThrowIfCancellationRequested();
            ArgumentNullException.ThrowIfNull(p.Source);
            var nu = RebuildControlCount(p.DegreeU, p.SpansU, nameof(p.DegreeU), nameof(p.SpansU));
            var nv = RebuildControlCount(p.DegreeV, p.SpansV, nameof(p.DegreeV), nameof(p.SpansV));
            samples += RequireRefitSamples(nu, nv);
            if (samples > SharedRefitLimit)
                throw new ArgumentException("The selected patches exceed the shared sample budget.", nameof(patches));
        }

        var charts = new SharedChart[patches.Length];
        for (var i = 0; i < charts.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            charts[i] = new(patches[i]);
        }
        var directions = new ChartLinks(2 * charts.Length);
        var corners = new ChartLinks(4 * charts.Length);
        foreach (var join in joins)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var (f, a, g, b, flip) = join;
            if ((uint)f >= charts.Length || (uint)g >= charts.Length)
                throw new ArgumentOutOfRangeException(nameof(joins));
            var u = charts[f].Claim(a);
            var v = charts[g].Claim(b);
            if (f == g)
            {
                if (u != v || flip)
                    throw new ArgumentException("A seam must connect opposite sides in matching order.", nameof(joins));
            }
            else
            {
                if (charts[f].Degree(u) != charts[g].Degree(v) || charts[f].Knots[u].Length != charts[g].Knots[v].Length)
                    throw new NotSupportedException($"The degrees or spans along patches {f} and {g} differ.");
                directions.Link(2 * f + u, 2 * g + v, flip);
            }
            corners.Link(4 * f + ChartCorner(a, false), 4 * g + ChartCorner(b, flip), false);
            corners.Link(4 * f + ChartCorner(a, true), 4 * g + ChartCorner(b, !flip), false);
        }

        ShareRefitKnots(charts, directions, cancellationToken);
        CheckSharedCertificates(charts, installed: false, cancellationToken);
        foreach (var chart in charts)
        {
            var p = chart.Plan;
            chart.Fit = p.Source.FitWithHeldBoundaries(p.DegreeU, p.DegreeV, chart.Knots[0], chart.Knots[1],
                p.Held, cancellationToken);
            chart.Points = chart.Fit.ControlPoints.ToArray();
        }
        CheckSharedCertificates(charts, installed: true, cancellationToken);

        AgreeRefitCorners(charts, corners, cancellationToken);
        foreach (var join in joins)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var (f, a, g, b, flip) = join;
            if (f > g)
                (f, a, g, b) = (g, b, f, a);
            var source = new BoundaryControlRow(charts[f].Fit, a);
            var destination = new BoundaryControlRow(charts[g].Fit, b);
            for (var i = 0; i < source.Count; i++)
            {
                var from = source.Index(i);
                var to = destination.Index(flip ? source.Count - 1 - i : i);
                charts[g].Points[to.U * charts[g].Fit._countV + to.V] =
                    charts[f].Points[from.U * charts[f].Fit._countV + from.V];
            }
        }

        var result = new BSplineSurface[charts.Length];
        var bounds = new double[charts.Length];
        var accepted = true;
        for (var i = 0; i < charts.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var chart = charts[i];
            var fit = chart.Fit;
            foreach (var side in HeldSides(chart.Plan.Held))
            {
                var row = new BoundaryControlRow(fit, side);
                for (var j = 0; j < row.Count; j++)
                {
                    var at = row.Index(j);
                    if (chart.Points[at.U * fit._countV + at.V] != row.Point(j))
                        throw new NotSupportedException($"A shared control would change the held side {side} of patch {i}.");
                }
            }
            var final = new BSplineSurface(fit.DegreeU, fit.DegreeV, chart.Points, fit.KnotsU, fit.KnotsV);
            result[i] = final;
            bounds[i] = chart.Plan.Source.GetCertifiedDeviationBound(final, cancellationToken);
            accepted &= bounds[i] <= maximumDeviation;
        }
        cancellationToken.ThrowIfCancellationRequested();
        return (accepted ? result : null, bounds);
    }

    private const int SharedRefitLimit = 1 << 22;

    private sealed class SharedChart
    {
        internal readonly SplinePatchRefitPlan Plan;
        internal readonly double[][] Knots;
        internal BSplineSurface Fit;
        internal Point3d[] Points = [];
        private SurfaceBoundarySides _used;

        internal SharedChart(SplinePatchRefitPlan plan)
        {
            Plan = plan;
            Fit = plan.Source;
            var (u, v) = plan.Source.PlanHeldRefit(plan.DegreeU, plan.DegreeV, plan.SpansU, plan.SpansV, plan.Held);
            Knots = [u, v];
        }

        internal int Degree(int direction) => direction == 0 ? Plan.DegreeU : Plan.DegreeV;

        internal bool HeldAlong(int direction) => (Plan.Held & (direction == 0
            ? SurfaceBoundarySides.MinimumV | SurfaceBoundarySides.MaximumV
            : SurfaceBoundarySides.MinimumU | SurfaceBoundarySides.MaximumU)) != 0;

        internal int Claim(SurfaceBoundarySides side)
        {
            var direction = side switch
            {
                SurfaceBoundarySides.MinimumV or SurfaceBoundarySides.MaximumV => 0,
                SurfaceBoundarySides.MinimumU or SurfaceBoundarySides.MaximumU => 1,
                _ => throw new ArgumentOutOfRangeException(nameof(side), "Choose exactly one side."),
            };
            if (((Plan.Held | _used) & side) != 0)
                throw new ArgumentException("A shared side cannot be held or paired twice.", nameof(side));
            _used |= side;
            return direction;
        }

        internal int VertexIndex(int corner) => (corner >> 1) * (Fit.ControlPointCountU - 1) * Fit._countV +
            (corner & 1) * (Fit._countV - 1);

        internal bool FixedCorner(int corner)
        {
            var u = corner < 2 ? SurfaceBoundarySides.MinimumU : SurfaceBoundarySides.MaximumU;
            var v = (corner & 1) == 0 ? SurfaceBoundarySides.MinimumV : SurfaceBoundarySides.MaximumV;
            return (Plan.Held & (u | v)) != 0;
        }
    }

    // Keys appear as face-major (U, V) for directions, or in lexicographic (u, v) corner order.
    private static int ChartCorner(SurfaceBoundarySides side, bool last) => side switch
    {
        SurfaceBoundarySides.MinimumU => last ? 1 : 0,
        SurfaceBoundarySides.MaximumU => last ? 3 : 2,
        SurfaceBoundarySides.MinimumV => last ? 2 : 0,
        SurfaceBoundarySides.MaximumV => last ? 3 : 1,
        _ => throw new ArgumentOutOfRangeException(nameof(side)),
    };

    // edit.rs::groups. Every member's orientation is relative to the smallest key.
    // The order of discovery decides which held member leads a group.
    private sealed class ChartLinks(int count)
    {
        private readonly List<(int To, bool Flip)>?[] _links = new List<(int, bool)>?[count];

        internal void Link(int first, int second, bool reversed)
        {
            (_links[first] ??= []).Add((second, reversed));
            (_links[second] ??= []).Add((first, reversed));
        }

        internal IEnumerable<(List<(int Key, bool Flip)> Members, bool Odd)> Groups(CancellationToken token)
        {
            var reached = new bool?[_links.Length];
            for (var root = 0; root < _links.Length; root++)
            {
                token.ThrowIfCancellationRequested();
                if (_links[root] is null || reached[root].HasValue)
                    continue;
                var members = new List<(int Key, bool Flip)> { (root, false) };
                reached[root] = false;
                var odd = false;
                for (var i = 0; i < members.Count; i++)
                {
                    token.ThrowIfCancellationRequested();
                    var (key, way) = members[i];
                    foreach (var (next, flip) in _links[key]!)
                    {
                        var orientation = way != flip;
                        if (reached[next] is { } seen)
                            odd |= seen != orientation;
                        else
                        {
                            reached[next] = orientation;
                            members.Add((next, orientation));
                        }
                    }
                }
                yield return (members, odd);
            }
        }
    }

    private static void ShareRefitKnots(SharedChart[] charts, ChartLinks directions, CancellationToken token)
    {
        foreach (var (members, odd) in directions.Groups(token))
        {
            var index = members.FindIndex(item => charts[item.Key / 2].HeldAlong(item.Key % 2));
            var (leader, direction) = members[Math.Max(0, index)];
            var knots = charts[leader / 2].Knots[leader % 2];
            if (odd && !BoundaryKnotsMatch(knots, knots, reversed: true))
                throw new NotSupportedException($"The spans of patch {leader / 2} disagree around a reversed cycle.");

            foreach (var (key, flip) in members)
            {
                if (key == leader)
                    continue;
                var chart = charts[key / 2];
                // Carry directly from the leader. Sequential map-and-round would drift
                // by an ulp on a long chain of patches with different domains.
                var carried = CarryBoundaryKnots(knots, chart.Knots[key % 2], direction != flip);
                if (carried is null || chart.HeldAlong(key % 2) && !carried.AsSpan().SequenceEqual(chart.Knots[key % 2]))
                    throw new NotSupportedException($"Patches {leader / 2} and {key / 2} disagree on their shared spans.");
                chart.Knots[key % 2] = carried;
            }
        }
    }

    private static void CheckSharedCertificates(SharedChart[] charts, bool installed, CancellationToken token)
    {
        var total = 0L;
        foreach (var chart in charts)
        {
            token.ThrowIfCancellationRequested();
            var p = chart.Plan;
            ReadOnlySpan<double> u = installed ? chart.Fit.KnotsU : chart.Knots[0];
            ReadOnlySpan<double> v = installed ? chart.Fit.KnotsV : chart.Knots[1];
            total += p.Source.GetConstrainedRefitBudget(p.DegreeU, p.DegreeV, u, v).CertificatePoints;
            if (total > SharedRefitLimit)
                throw new ArgumentException("The selected patches exceed the shared certificate budget.");
        }
    }

    private static void AgreeRefitCorners(SharedChart[] charts, ChartLinks corners, CancellationToken token)
    {
        foreach (var (members, _) in corners.Groups(token))
        {
            var index = members.FindIndex(item => charts[item.Key / 4].FixedCorner(item.Key % 4));
            var leader = members[Math.Max(0, index)].Key;
            var primary = charts[leader / 4];
            var point = primary.Points[primary.VertexIndex(leader % 4)];
            foreach (var (key, _) in members)
            {
                var chart = charts[key / 4];
                var at = chart.VertexIndex(key % 4);
                if (chart.FixedCorner(key % 4) && chart.Points[at] != point)
                    throw new NotSupportedException($"Held corners of patches {leader / 4} and {key / 4} disagree.");
                chart.Points[at] = point;
            }
        }
    }
}
