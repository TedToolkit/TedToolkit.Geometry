// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the isolated tangent-point search in intersect/adv_surface_intersector/tangent_contacts.rs.

namespace TedToolkit.Geometry;

/// <summary>Represents the pair of parameter patches from which to start a stationary contact search.</summary>
/// <param name="First">The patch in the first surface's working rectangle.</param>
/// <param name="Second">The patch in the second surface's working rectangle.</param>
public readonly record struct SplineContactSeedPatches(Bounds2d First, Bounds2d Second);

public static partial class SurfaceIntersections
{
    /// <summary>Finds stationary contacts on two spline surfaces from paired seed patches and collapsed edges.</summary>
    /// <param name="first">The first spline support.</param>
    /// <param name="firstDomain">The positive-area working rectangle on the first support.</param>
    /// <param name="second">The second spline support.</param>
    /// <param name="secondDomain">The positive-area working rectangle on the second support.</param>
    /// <param name="seeds">Pairs of positive-area patches inside the working rectangles.</param>
    /// <param name="tolerance">The finite positive model-space tolerance used for refinement and inconclusive identity comparisons.</param>
    /// <param name="cancellationToken">Cancels candidate refinement or comparison.</param>
    /// <returns>The discovered contacts, with the model-space midpoint and the original UV pair for each.</returns>
    /// <remarks>Each patch supplies five starts in both surface orders. Collapsed edges of both working
    /// rectangles are tested even when the seed list is empty. Distinct certified stationary roots remain
    /// separate even inside the model tolerance.</remarks>
    /// <exception cref="ArgumentNullException">A spline is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A working rectangle, patch pair, or tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static SplineTangentContact[] FindSplineStationaryContacts(BSplineSurface first, Bounds2d firstDomain,
        BSplineSurface second, Bounds2d secondDomain, ReadOnlySpan<SplineContactSeedPatches> seeds, double tolerance = 1e-6,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        ValidateSectionTolerance(tolerance);
        ValidateSplineSectionDomain(first, firstDomain, nameof(firstDomain));
        ValidateSplineSectionDomain(second, secondDomain, nameof(secondDomain));
        cancellationToken.ThrowIfCancellationRequested();
        foreach (var pair in seeds)
            if (!ContainsPatch(firstDomain, pair.First) || !ContainsPatch(secondDomain, pair.Second))
                throw new ArgumentOutOfRangeException(nameof(seeds));

        var forward = new StationaryContactSearch(first, firstDomain, second, secondDomain, cancellationToken);
        var reverse = new StationaryContactSearch(second, secondDomain, first, firstDomain, cancellationToken);
        var contacts = new List<SplineTangentContact>();
        foreach (var site in FindSplinePolePairs(first, firstDomain, second, secondDomain, tolerance, cancellationToken))
            Accept(site, allowPole: true);
        foreach (var site in FindSplinePolePairs(second, secondDomain, first, firstDomain, tolerance, cancellationToken))
            Accept(new(site.Second, site.First), allowPole: true);
        ReadOnlySpan<Point2d> fractions = [new(.5, .5), new(.2, .2), new(.8, .2), new(.2, .8), new(.8, .8)];
        foreach (var pair in seeds)
        foreach (var fraction in fractions)
        {
            if (forward.TryRefine(pair, new(pair.First.Evaluate(fraction.X, fraction.Y), pair.Second.Midpoint), out var site))
                Accept(site);
            var swapped = new SplineContactSeedPatches(pair.Second, pair.First);
            if (reverse.TryRefine(swapped, new(pair.Second.Evaluate(fraction.X, fraction.Y), pair.First.Midpoint), out site))
                Accept(new(site.Second, site.First));
        }
        return contacts.ToArray();

        void Accept(SectionUvPair site, bool allowPole = false)
        {
            if (!TryReadStation(first, firstDomain, second, secondDomain, site, out var station) ||
                !allowPole && !(station.First.IsRegular && station.Second.IsRegular) ||
                station.NormalGap(GetNormalSign(station)).Length > TangentNormalLimit ||
                station.Gap.Length > Math.Max(1e-7 * tolerance, 1e-14 * (1 + station.Point.MaximumMagnitude)) ||
                !SurfacesMeetAt(first, firstDomain, second, secondDomain, site))
                return;
            var reach = 100 * tolerance;
            foreach (var prior in contacts)
                if (prior.Sample.Point.OffsetFrom(station.Point).Length < reach &&
                    forward.Compare(new(prior.Sample.FirstParameters, prior.Sample.SecondParameters), site) != false)
                    return;
            contacts.Add(station.ToContact());
        }

        static bool ContainsPatch(Bounds2d outer, Bounds2d inner) =>
            inner.Width > 0 && inner.Height > 0 && outer.Contains(inner.Min) && outer.Contains(inner.Max);
    }

    private static IEnumerable<SectionUvPair> FindSplinePolePairs(BSplineSurface source, Bounds2d sourceDomain,
        BSplineSurface target, Bounds2d targetDomain, double tolerance, CancellationToken cancellationToken)
    {
        var bounds = target.GetControlNetBounds();
        foreach (var (site, along, fixedParameter, upper) in CollapsedEdgeSites(sourceDomain))
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (TryProject(site, along, fixedParameter, upper, out var foot))
                yield return new(site, foot);
        }

        bool TryProject(Point2d site, SurfaceParameterAxis along, double fixedParameter, bool upper, out Point2d foot)
        {
            foot = default;
            var range = along == SurfaceParameterAxis.U ? sourceDomain.U : sourceDomain.V;
            var side = upper ? SplineKnotSide.Left : SplineKnotSide.Right;
            try
            {
                if (!source.TryClassifyCollapsedIsocurve(along, fixedParameter, out var collapsed, range, fixedSide: side) || !collapsed)
                    return false;
                var p = source.EvaluateDerivatives(site.X, site.Y, 0, Span<Vector3d>.Empty,
                    along == SurfaceParameterAxis.V ? side : SplineKnotSide.Right,
                    along == SurfaceParameterAxis.U ? side : SplineKnotSide.Right);
                var limit = Math.Max(1e-7 * tolerance, 1e-14 * (1 + p.MaximumMagnitude));
                if (!bounds.Contains(p, limit) || !target.TryDropPoint(p, out var candidate, targetDomain,
                        SurfacePointDropMode.OnSurface, limit))
                    return false;
                foot = candidate.Parameters;
                return true;
            }
            catch (ArithmeticException)
            {
                return false;
            }
        }

        static (Point2d Site, SurfaceParameterAxis Along, double Fixed, bool Upper)[] CollapsedEdgeSites(Bounds2d domain) =>
        [
            (domain.Evaluate(.5, 0), SurfaceParameterAxis.U, domain.Min.Y, false),
            (domain.Evaluate(.5, 1), SurfaceParameterAxis.U, domain.Max.Y, true),
            (domain.Evaluate(0, .5), SurfaceParameterAxis.V, domain.Min.X, false),
            (domain.Evaluate(1, .5), SurfaceParameterAxis.V, domain.Max.X, true),
        ];
    }

    private sealed partial class StationaryContactSearch(BSplineSurface first, Bounds2d firstDomain,
        BSplineSurface second, Bounds2d secondDomain, CancellationToken cancellationToken)
    {
        private readonly ParameterInterval[] _domain = [firstDomain.U, firstDomain.V, secondDomain.U, secondDomain.V];

        public bool TryRefine(SplineContactSeedPatches seed, SectionUvPair start, out SectionUvPair result)
        {
            result = default;
            var location = start;
            var windowA = Grow(seed.First, firstDomain);
            var windowB = Grow(seed.Second, secondDomain);
            if (!TryReadJet(first, firstDomain, start.First, out var fixedJet))
                return false;

            // Bring the second point toward the foot of the first before solving the coupled system.
            for (var iteration = 0; iteration < 8; iteration++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (!TryReadJet(second, secondDomain, location.Second, out var moving))
                    return false;
                var gap = fixedJet.Point.OffsetFrom(moving.Point);
                var uu = moving.U.Dot(moving.U);
                var uv = moving.U.Dot(moving.V);
                var vv = moving.V.Dot(moving.V);
                var determinant = uu * vv - uv * uv;
                if (!(determinant > 0 && double.IsFinite(determinant)))
                    break;
                var x = moving.U.Dot(gap);
                var y = moving.V.Dot(gap);
                var next = new Point2d(Step(location.Second.X, (vv * x - uv * y) / determinant, _domain[2]),
                    Step(location.Second.Y, (uu * y - uv * x) / determinant, _domain[3]));
                if (!next.IsFinite)
                    return false;
                var movement = next.OffsetFrom(location.Second);
                location = new(location.First, next);
                if (Math.Abs(movement.X) / _domain[2].Length + Math.Abs(movement.Y) / _domain[3].Length < 1e-12)
                    break;
            }

            Span<double> coordinates = stackalloc double[4];
            Span<double> values = stackalloc double[4];
            Span<double> jacobian = stackalloc double[16];
            Span<double> step = stackalloc double[4];
            for (var iteration = 0; iteration < 25; iteration++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                ReadCoordinates(location, coordinates);
                if (!TryLinearize(coordinates, values, jacobian))
                    return false;
                for (var row = 0; row < 4; row++)
                    values[row] = -values[row];
                if (new DenseMatrix(4, 4, jacobian).Solve(values, step) != LinearSolveStatus.Success)
                    return false;
                var relative = 0d;
                for (var axis = 0; axis < 4; axis++)
                {
                    var range = _domain[axis];
                    var limit = range.Length / 4;
                    if (!double.IsFinite(step[axis]))
                        return false;
                    var delta = Math.Clamp(step[axis], -limit, limit);
                    relative = Math.Max(relative, Math.Abs(delta) / range.Length);
                    coordinates[axis] = range.Clamp(coordinates[axis] + delta);
                }
                location = new(new(coordinates[0], coordinates[1]), new(coordinates[2], coordinates[3]));
                if (!windowA.Contains(location.First) || !windowB.Contains(location.Second))
                    return false;
                if (relative < 1e-13)
                {
                    result = location;
                    return true;
                }
            }
            return false;

            static double Step(double value, double delta, ParameterInterval range) =>
                range.Clamp(value + Math.Clamp(delta, -range.Length / 4, range.Length / 4));

            static Bounds2d Grow(Bounds2d seed, Bounds2d range) => new(
                Math.Max(range.Min.X, seed.Min.X - .5 * seed.Width), Math.Max(range.Min.Y, seed.Min.Y - .5 * seed.Height),
                Math.Min(range.Max.X, seed.Max.X + .5 * seed.Width), Math.Min(range.Max.Y, seed.Max.Y + .5 * seed.Height));
        }

        private static void ReadCoordinates(SectionUvPair site, Span<double> target)
        {
            target[0] = site.First.X;
            target[1] = site.First.Y;
            target[2] = site.Second.X;
            target[3] = site.Second.Y;
        }

        private bool TryLinearize(ReadOnlySpan<double> coordinates, Span<double> values, Span<double> jacobian)
        {
            if (!TryReadJet(first, firstDomain, new(coordinates[0], coordinates[1]), out var a) ||
                !TryReadJet(second, secondDomain, new(coordinates[2], coordinates[3]), out var b))
                return false;
            var d = a.Point.OffsetFrom(b.Point);
            var n = b.U.Cross(b.V);
            var ns = b.UU.Cross(b.V).Add(b.U.Cross(b.UV));
            var nt = b.UV.Cross(b.V).Add(b.U.Cross(b.VV));
            values[0] = d.Dot(b.U);
            values[1] = d.Dot(b.V);
            values[2] = a.U.Dot(n);
            values[3] = a.V.Dot(n);
            jacobian[0] = a.U.Dot(b.U);
            jacobian[1] = a.V.Dot(b.U);
            jacobian[2] = -b.U.Dot(b.U) + d.Dot(b.UU);
            jacobian[3] = -b.V.Dot(b.U) + d.Dot(b.UV);
            jacobian[4] = a.U.Dot(b.V);
            jacobian[5] = a.V.Dot(b.V);
            jacobian[6] = -b.U.Dot(b.V) + d.Dot(b.UV);
            jacobian[7] = -b.V.Dot(b.V) + d.Dot(b.VV);
            jacobian[8] = a.UU.Dot(n);
            jacobian[9] = a.UV.Dot(n);
            jacobian[10] = a.U.Dot(ns);
            jacobian[11] = a.U.Dot(nt);
            jacobian[12] = a.UV.Dot(n);
            jacobian[13] = a.VV.Dot(n);
            jacobian[14] = a.V.Dot(ns);
            jacobian[15] = a.V.Dot(nt);
            return true;
        }

        private static bool TryReadJet(BSplineSurface surface, Bounds2d domain, Point2d point, out StationaryJet jet)
        {
            jet = default;
            try
            {
                Span<Vector3d> derivatives = stackalloc Vector3d[5];
                var p = surface.EvaluateDerivatives(point.X, point.Y, 2, derivatives,
                    point.X == domain.Min.X ? SplineKnotSide.Right : SplineKnotSide.Left,
                    point.Y == domain.Min.Y ? SplineKnotSide.Right : SplineKnotSide.Left);
                jet = new(p, derivatives[2], derivatives[0], derivatives[4], derivatives[3], derivatives[1]);
                return true;
            }
            catch (ArithmeticException)
            {
                return false;
            }
        }

        private readonly record struct StationaryJet(Point3d Point, Vector3d U, Vector3d V, Vector3d UU, Vector3d UV, Vector3d VV);
    }
}
