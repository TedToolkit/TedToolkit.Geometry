// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the free tangent solve and midpoint in intersect/surface_intersector/tangent_tracer.rs.

namespace TedToolkit.Geometry;

/// <summary>A refined contact with parallel surface normals and a witness in each input chart.</summary>
/// <param name="Sample">The midpoint of the two evaluated positions and their original chart coordinates.</param>
/// <param name="SurfaceGap">The model-space distance between the two evaluated surface positions.</param>
public readonly record struct SplineTangentContact(SurfaceIntersectionSample Sample, double SurfaceGap);

public static partial class SurfaceIntersections
{
    private const double TangentNormalLimit = 1e-8;

    /// <summary>Refines a paired spline witness to a nearby contact with parallel normals.</summary>
    /// <param name="first">The first spline surface.</param>
    /// <param name="second">The second spline surface.</param>
    /// <param name="firstSeed">The initial position in the first active chart.</param>
    /// <param name="secondSeed">The initial position in the second active chart.</param>
    /// <param name="contact">The refined midpoint and two UV witnesses on success.</param>
    /// <param name="tolerance">The positive finite model tolerance guiding the local solve.</param>
    /// <param name="cancellationToken">Cancels the local solve.</param>
    /// <returns>True when the residual surface gap is consistent with evaluation rounding and both normals are parallel within the angular limit.</returns>
    /// <remarks>Internal knots use the left limit. An active lower boundary uses the in-domain right limit.</remarks>
    /// <exception cref="ArgumentNullException">Either spline is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A seed is outside its active chart or the tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryRefineSplineTangentContact(BSplineSurface first, BSplineSurface second, Point2d firstSeed, Point2d secondSeed,
        out SplineTangentContact contact, double tolerance = 1e-6, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        ValidateSectionTolerance(tolerance);
        var a = first.ActiveSurfaceBounds;
        var b = second.ActiveSurfaceBounds;
        if (!firstSeed.IsFinite || !a.Contains(firstSeed))
            throw new ArgumentOutOfRangeException(nameof(firstSeed));
        if (!secondSeed.IsFinite || !b.Contains(secondSeed))
            throw new ArgumentOutOfRangeException(nameof(secondSeed));
        return TryRefineTangentContact(first, a, second, b, new(firstSeed, secondSeed), tolerance, out contact, cancellationToken);
    }

    private static bool TryRefineTangentContact(BSplineSurface first, Bounds2d firstDomain, BSplineSurface second, Bounds2d secondDomain,
        SectionUvPair seed, double tolerance, out SplineTangentContact contact, CancellationToken cancellationToken = default)
    {
        contact = default;
        cancellationToken.ThrowIfCancellationRequested();
        if (!TryReadStation(first, firstDomain, second, secondDomain, seed, out var station))
            return false;
        var search = new SplineContactSearch(first, firstDomain, second, secondDomain, tolerance, cancellationToken);
        var normalSign = GetNormalSign(station);
        if (station.NormalGap(normalSign).Length > TangentNormalLimit || station.Gap.Length > tolerance / 10 || !search.Meets(station.Site))
        {
            if (!search.TryCorrect(station.Site, new(SplineContactTraceMode.Tangent, normalSign), out station) || !search.Meets(station.Site))
                return false;
        }
        if (!station.Point.IsFinite)
            return false;
        contact = station.ToContact();
        return true;
    }

    private static double GetNormalSign(ContactStation station) => station.First.Normal.Dot(station.Second.Normal) < 0 ? -1 : 1;

    private static bool TryReadStation(BSplineSurface first, Bounds2d firstDomain, BSplineSurface second, Bounds2d secondDomain,
        SectionUvPair site, out ContactStation station)
    {
        station = default;
        if (!TryReadContactJet(first, firstDomain, site.First, out var a) || !TryReadContactJet(second, secondDomain, site.Second, out var b))
            return false;
        station = new(site, a, b);
        return station.Point.IsFinite;
    }

    private static bool TryReadContactJet(BSplineSurface surface, Bounds2d domain, Point2d site, out TangentContactJet jet)
    {
        var sideU = site.X == domain.U.Min ? SplineKnotSide.Right : SplineKnotSide.Left;
        var sideV = site.Y == domain.V.Min ? SplineKnotSide.Right : SplineKnotSide.Left;
        jet = default;
        try
        {
            Span<Vector3d> derivatives = stackalloc Vector3d[5];
            var p = surface.EvaluateDerivatives(site.X, site.Y, 2, derivatives, sideU, sideV);
            var (v, vv, u, uv, uu) = (derivatives[0], derivatives[1], derivatives[2], derivatives[3], derivatives[4]);
            var scale = Math.Max(u.MaximumMagnitude, v.MaximumMagnitude);
            var du = scale > 0 ? u.Divide(scale) : default;
            var dv = scale > 0 ? v.Divide(scale) : default;
            var cross = du.Cross(dv);
            if (cross.Length <= 1e-12 * (du.LengthSquared + dv.LengthSquared) ||
                !cross.TryGetLengthAndDirection(out var length, out var n))
            {
                if (!surface.TryEvaluateNormal(site.X, site.Y, out n, sideU, sideV))
                    return false;
                jet = new(p, u, v, n, default, default, false);
                return true;
            }
            var mixed = uv.Divide(scale);
            var cu = du.CrossDerivative(dv, uu.Divide(scale), mixed);
            var cv = du.CrossDerivative(dv, mixed, vv.Divide(scale));
            var nu = cu.Subtract(n.Scale(n.Dot(cu))).Divide(length);
            var nv = cv.Subtract(n.Scale(n.Dot(cv))).Divide(length);
            jet = new(p, u, v, n, nu, nv, true);
            return nu.IsFinite && nv.IsFinite;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    private static bool SurfacesMeetAt(BSplineSurface first, Bounds2d firstDomain, BSplineSurface second, Bounds2d secondDomain, SectionUvPair uv)
    {
        return TryEnclose(first, firstDomain, uv.First, out var pa) &&
            TryEnclose(second, secondDomain, uv.Second, out var pb) && (pa - pb).ScaledLength().Low <= 1e-17;

        static bool TryEnclose(BSplineSurface surface, Bounds2d domain, Point2d at, out RoundedVector3d point)
        {
            // The solver rounds each parameter. Require a possible meeting within one adjacent double on each axis.
            var u = Around(at.X, domain.U, surface.KnotsU);
            var v = Around(at.Y, domain.V, surface.KnotsV);
            var ok = SurfaceCertification.TryReadGapSurfaceJet(surface, u, v, 0, out var jet);
            point = jet.Position;
            return ok;
        }

        static RoundedInterval Around(double value, ParameterInterval range, ReadOnlySpan<double> knots) =>
            new(range.Clamp(Math.BitDecrement(value)), value > range.Min && knots.Contains(value)
                ? value : range.Clamp(Math.BitIncrement(value)));
    }

    private readonly record struct TangentContactJet(Point3d Point, Vector3d U, Vector3d V, Vector3d Normal, Vector3d Nu, Vector3d Nv,
        bool IsRegular);

    private readonly record struct ContactStation(SectionUvPair Site, TangentContactJet First, TangentContactJet Second)
    {
        public Vector3d Gap => First.Point.OffsetFrom(Second.Point);
        public Point3d Point => new(double.Lerp(First.Point.X, Second.Point.X, .5),
            double.Lerp(First.Point.Y, Second.Point.Y, .5), double.Lerp(First.Point.Z, Second.Point.Z, .5));
        public Vector3d NormalGap(double sign) => First.Normal.Subtract(Second.Normal.Scale(sign));
        public SplineTangentContact ToContact() => new(new(Point, Site.First, Site.Second), Gap.Length);
    }
}
