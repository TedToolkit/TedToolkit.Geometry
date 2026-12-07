// Adapts the closed-form recovery and lift checks in SolidCore's eval/pcurve.rs. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>Recovers parameter curves from spatial edges and their supporting surfaces.</summary>
public static partial class SurfaceParameterCurves
{
    internal const double MaximumTolerance = 1000;
    /// <summary>Recovers a closed-form UV curve on the edge's active parameter interval.</summary>
    /// <param name="surface">The analytic, tensor-product spline, or placed revolution support.</param>
    /// <param name="edge">The spatial support and active interval. An analytic line segment may extend
    /// along its line, and a full circle may use unwrapped angles. Reversal affects traversal only.</param>
    /// <param name="curve">The recovered polynomial or rational UV spline on success.</param>
    /// <param name="tolerance">The finite positive model-space tolerance, at most 1000 model units.</param>
    /// <param name="faceDomain">An optional chart rectangle used to select a preimage on a spline or revolution.</param>
    /// <returns>True when a closed-form candidate lifts to the edge within half the tolerance at the checked parameters.</returns>
    /// <remarks>
    /// The result uses the spatial curve's parameter and direction. Periodic coordinates may extend
    /// beyond one turn. The lift check samples endpoints, the interval interior, and spline knot spans.
    /// </remarks>
    /// <exception cref="ArgumentNullException">The surface or spatial curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The interval, tolerance, or face rectangle is invalid.</exception>
    /// <exception cref="NotSupportedException">The surface supplies no supported projection domain.</exception>
    public static bool TryRecoverExact(ISurface3d surface, SurfaceBoundaryEdge edge,
        [NotNullWhen(true)] out ICurve2d? curve, double tolerance = 1e-7, Bounds2d? faceDomain = null)
    {
        ArgumentNullException.ThrowIfNull(surface);
        ValidateRecoveryOptions(tolerance, faceDomain);
        ValidateEdgeInterval(edge, evaluateSpatialCurve: true);
        return TryRecoverExact(surface, SurfaceBoundaryExtent.ExtentChart.FromSurface(surface), edge,
            out curve, tolerance, faceDomain);
    }

    private static void ValidateRecoveryOptions(double tolerance, Bounds2d? faceDomain)
    {
        if (!(tolerance > 0 && tolerance <= MaximumTolerance))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (faceDomain is { } box && !(box.IsDefined && box.IsValid &&
            double.IsFinite(box.Width) && double.IsFinite(box.Height)))
            throw new ArgumentOutOfRangeException(nameof(faceDomain));
    }

    private static void ValidateEdgeInterval(SurfaceBoundaryEdge edge, bool evaluateSpatialCurve)
    {
        ArgumentNullException.ThrowIfNull(edge.Curve);
        var range = edge.Interval;
        if (!(range.Length > 0 && double.IsFinite(range.Length)) ||
            (evaluateSpatialCurve && edge.Curve is not (Circle3d or Ellipse3d or LineSegment3d) &&
             !(range.Min >= edge.Curve.DomainStart && range.Max <= edge.Curve.DomainEnd)))
            throw new ArgumentOutOfRangeException(nameof(edge), "The edge must have a finite active interval inside its spatial curve.");
    }

    private static bool TryRecoverExact(ISurface3d surface, SurfaceBoundaryExtent.ExtentChart chart,
        SurfaceBoundaryEdge edge, [NotNullWhen(true)] out ICurve2d? curve, double tolerance, Bounds2d? faceDomain)
    {
        curve = null;
        try
        {
            foreach (var candidate in Candidates(surface, chart, edge.Curve, edge.Interval, faceDomain, tolerance))
            {
                if (!Lifts(surface, chart, edge.Curve, candidate, edge.Interval, 0.5 * tolerance))
                    continue;
                curve = candidate;
                return true;
            }
        }
        catch (ArithmeticException)
        {
            return false;
        }
        return false;
    }

    private static IEnumerable<ICurve2d> Candidates(ISurface3d surface, SurfaceBoundaryExtent.ExtentChart chart,
        ICurve3d curve, ParameterInterval range, Bounds2d? faceDomain, double tolerance)
    {
        var plane = surface as PlanarSurface3d ?? TryReadAffinePatch(surface);
        if (plane is not null)
        {
            if (OnPlane(plane, curve, range) is { } mapped)
                yield return mapped;
            yield break;
        }

        if (ReadFrame(surface) is { } frame)
        {
            var circle = curve switch
            {
                Circle3d full => full,
                CircularArc3d arc => arc.Circle,
                _ => (Circle3d?)null,
            };
            if (circle is { } c)
            {
                if (OnCircularSurface(surface, frame, c, range) is { } circular)
                    yield return circular;
                yield break;
            }
            if ((surface is ConeSurface3d or CylinderSurface3d) && (curve is Line3d or LineSegment3d))
            {
                var middle = frame.ToLocal(curve.Evaluate(range.Evaluate(.5)));
                var angle = Math.Atan2(middle.Y, middle.X);
                var start = frame.ToLocal(curve.Evaluate(range.Min)).Z;
                var end = frame.ToLocal(curve.Evaluate(range.Max, SplineKnotSide.Left)).Z;
                yield return Segment(range, new(angle, start), new(angle, end));
            }
            yield break;
        }

        foreach (var candidate in AffineCandidates(chart, curve, range, faceDomain, tolerance))
            yield return candidate;
    }

    internal static PlanarSurface3d? TryReadAffinePatch(ISurface3d surface, double relativeTolerance = 1e-9)
    {
        if (surface is not BSplineSurface { DegreeU: 1, DegreeV: 1 } patch ||
            !patch.Weights.IsEmpty || patch.ControlPoints.Length != 4)
            return null;
        var points = patch.ControlPoints;
        var size = 1d;
        foreach (var point in points)
            size = Math.Max(size, point.OffsetFrom(default).MaximumMagnitude);
        var u = points[2].OffsetFrom(points[0]);
        var v = points[1].OffsetFrom(points[0]);
        if (points[3].OffsetFrom(points[1]).Subtract(u).Length > relativeTolerance * size)
            return null;
        var (a, b) = patch.DomainU;
        var (c, d) = patch.DomainV;
        u = u.Divide(b - a);
        v = v.Divide(d - c);
        if (!(u.Cross(v).Length > relativeTolerance * size * size))
            return null;
        var origin = points[0].Along(u, -a).Along(v, -c);
        return origin.IsFinite && u.IsFinite && v.IsFinite ? new PlanarSurface3d(origin, u, v) : null;
    }

    internal static ICurve2d? OnPlane(PlanarSurface3d plane, ICurve3d curve, ParameterInterval range)
    {
        Point2d Map(Vector3d offset)
        {
            if (SurfaceProjector.ProjectPlaneDisplacement(plane, offset) is { } projected && IsFinite(projected))
                return projected;
            throw new ArithmeticException("The planar coordinates are outside the finite range.");
        }

        Point2d Project(Point3d point) => Map(point.OffsetFrom(plane.Origin));

        if (curve is Line3d or LineSegment3d)
            return Segment(range, Project(curve.Evaluate(range.Min)), Project(curve.Evaluate(range.Max, SplineKnotSide.Left)));

        if (curve is Polyline3d polyline)
            curve = polyline.ToBSplineCurve();
        if (curve is BSplineCurve polynomial && polynomial.Weights.IsEmpty)
        {
            var active = Restrict(polynomial, range);
            var points = new Point2d[active.ControlPoints.Length];
            for (var i = 0; i < points.Length; i++)
                points[i] = Project(active.ControlPoints[i]);
            return new BSplineCurve2d(active.Degree, points, active.Knots);
        }

        var rational = curve switch
        {
            BSplineCurve weighted => weighted.ToHomogeneousCurve(),
            HomogeneousBSplineCurve homogeneous => homogeneous,
            _ => null,
        };
        if (rational is null)
            return null;
        var bounded = range.HasSameBounds(rational.DomainStart, rational.DomainEnd) ? rational : rational.Extract(range);
        var controls = new HomogeneousPoint2d[bounded.ControlPoints.Length];
        var origin = plane.Origin.OffsetFrom(default);
        for (var i = 0; i < controls.Length; i++)
        {
            var control = bounded.ControlPoints[i];
            // Affine projection in homogeneous coordinates keeps zero-weight directions intact.
            var uv = Map(control.Numerator.Subtract(origin.Scale(control.Weight)));
            controls[i] = new(new(uv.X, uv.Y), control.Weight);
        }
        return new HomogeneousBSplineCurve2d(bounded.Degree, controls, bounded.Knots);
    }

    private static BSplineCurve Restrict(BSplineCurve curve, ParameterInterval range) =>
        range.HasSameBounds(curve.DomainStart, curve.DomainEnd) ? curve : curve.Extract(range);

    private static Frame3d? ReadFrame(ISurface3d surface) => surface switch
    {
        CylinderSurface3d cylinder => cylinder.Frame,
        ConeSurface3d cone => cone.Frame,
        SphereSurface3d sphere => sphere.Frame,
        TorusSurface3d torus => torus.Frame,
        _ => null,
    };

    private static BSplineCurve2d? OnCircularSurface(ISurface3d surface, Frame3d axes, Circle3d circle,
        ParameterInterval range)
    {
        var frame = circle.Frame;
        var turn = frame.ZAxis.Dot(axes.ZAxis);
        if (Math.Abs(Math.Abs(turn) - 1) <= 1e-9)
        {
            var sign = Math.Sign(turn);
            var angle = Math.Atan2(frame.XAxis.Dot(axes.YAxis), frame.XAxis.Dot(axes.XAxis));
            var height = axes.ToLocal(circle.Center).Z;
            var v = surface switch
            {
                SphereSurface3d => Math.Atan2(height, circle.Radius),
                TorusSurface3d torus => PeriodicParameterMath.PositiveRemainder(
                    Math.Atan2(height, circle.Radius - torus.MajorRadius) - torus.TubeStartRadians, Math.Tau),
                _ => height,
            };
            return Segment(range, new(angle + sign * range.Min, v), new(angle + sign * range.Max, v));
        }

        var (ring, tube, phase) = surface switch
        {
            SphereSurface3d sphere => (0, sphere.Radius, 0),
            TorusSurface3d torus => (torus.MajorRadius, torus.MinorRadius, torus.TubeStartRadians),
            _ => default,
        };
        var size = 1 + ring + tube;
        if (tube == 0 || Math.Abs(turn) > 1e-9 || Math.Abs(circle.Radius - tube) > 1e-9 * size)
            return null;
        var middle = range.Evaluate(.5);
        var point = circle.Evaluate(middle);
        var local = axes.ToLocal(point);
        if (!axes.ToWorld(new Vector3d(local.X, local.Y, 0)).TryNormalizeDirection(out var radial))
            return null;
        var center = axes.Origin.Along(radial, ring);
        if (center.OffsetFrom(circle.Center).Length > 1e-9 * size)
            return null;
        var u = Math.Atan2(local.Y, local.X);
        var direction = Math.Sign(frame.ZAxis.Dot(radial.Cross(axes.ZAxis)));
        var delta = point.OffsetFrom(center);
        var middleV = Math.Atan2(delta.Dot(axes.ZAxis), delta.Dot(radial)) - phase;
        var intercept = middleV - direction * middle;
        return Segment(range, new(u, intercept + direction * range.Min), new(u, intercept + direction * range.Max));
    }

    private static IEnumerable<ICurve2d> AffineCandidates(SurfaceBoundaryExtent.ExtentChart chart,
        ICurve3d curve, ParameterInterval range, Bounds2d? faceDomain, double tolerance)
    {
        var startPoint = curve.Evaluate(range.Min);
        var middlePoint = curve.Evaluate(range.Evaluate(.5));
        var endPoint = curve.Evaluate(range.Max, SplineKnotSide.Left);
        var size = Math.Max(1, Math.Max(startPoint.OffsetFrom(default).MaximumMagnitude,
            Math.Max(middlePoint.OffsetFrom(default).MaximumMagnitude, endPoint.OffsetFrom(default).MaximumMagnitude)));
        var padding = 1e-9 * Math.Max(1, faceDomain?.MaximumLength ?? 1);
        var middle = ProjectIn(middlePoint);
        var start = ProjectIn(startPoint);
        var end = ProjectIn(endPoint);
        if (start is { } a && end is { } b)
        {
            if (middle is { } near)
            {
                a = chart.Unwrap(a, near);
                b = chart.Unwrap(b, near);
            }
            yield return Segment(range, a, b);
            if (middle is { } m)
            {
                yield return Segment(range, new(m.X, a.Y), new(m.X, b.Y));
                yield return Segment(range, new(a.X, m.Y), new(b.X, m.Y));
            }
        }
        if (middle is not { } mid)
            yield break;
        var quarter = curve.Evaluate(range.Evaluate(0.25));
        var threeQuarters = curve.Evaluate(range.Evaluate(0.75));
        if (chart.TryProject(quarter, mid, out var first) && chart.TryProject(threeQuarters, mid, out var last))
        {
            var du = last.X - first.X;
            var dv = last.Y - first.Y;
            yield return Centered(du, 0);
            yield return Centered(0, dv);
            yield return Centered(du, dv);
        }

        Point2d? ProjectIn(Point3d point)
        {
            if (chart.TryProject(point, null, out var uv, Math.Max(0.5 * tolerance, 1e-9 * size)) &&
                (faceDomain is not { } bounds || bounds.Contains(uv, padding)))
                return uv;
            return faceDomain is { } box &&
                chart.TryProject(point, new(box.U.Evaluate(.5), box.V.Evaluate(.5)), out uv, Math.Max(0.5 * tolerance, 1e-9 * size)) &&
                box.Contains(uv, padding) ? uv : null;
        }

        BSplineCurve2d Centered(double du, double dv) =>
            Segment(range, new(mid.X - du, mid.Y - dv), new(mid.X + du, mid.Y + dv));
    }

    private static bool Lifts(ISurface3d surface, SurfaceBoundaryExtent.ExtentChart chart, ICurve3d spatial,
        ICurve2d parameterCurve, ParameterInterval range, double tolerance)
    {
        // A tolerance larger than a small loop must never turn its pcurve into a point.
        Point3d? collapsedStart = parameterCurve is BSplineCurve2d { Degree: 1 } segment &&
            segment.ControlPoints is [var first, var last] && first == last ? spatial.Evaluate(range.Min) : null;
        const int samples = 16;
        for (var i = 0; i <= samples; i++)
        {
            if (!Matches(range.Evaluate((double)i / samples), i == samples ? SplineKnotSide.Left : SplineKnotSide.Right))
                return false;
        }
        var spatialKnots = spatial switch
        {
            BSplineCurve spline => spline.Knots,
            HomogeneousBSplineCurve spline => spline.Knots,
            _ => default,
        };
        var planarKnots = parameterCurve switch
        {
            BSplineCurve2d spline => spline.Knots,
            HomogeneousBSplineCurve2d spline => spline.Knots,
            _ => default,
        };
        if (!MatchSpans(spatialKnots) || !MatchSpans(planarKnots))
            return false;
        if (spatial is Polyline3d polyline)
        {
            for (var i = Math.Max(1, (int)Math.Floor(range.Min) + 1); i < polyline.Points.Length && i < range.Max; i++)
            {
                if (!Matches(i, SplineKnotSide.Right))
                    return false;
            }
        }
        return true;

        bool MatchSpans(ReadOnlySpan<double> knots)
        {
            for (var i = 1; i < knots.Length; i++)
            {
                var a = Math.Max(range.Min, knots[i - 1]);
                var b = Math.Min(range.Max, knots[i]);
                if (a >= b)
                    continue;
                if (!Matches(0.5 * a + 0.5 * b, SplineKnotSide.Right) ||
                    !Matches(a, SplineKnotSide.Right) || !Matches(b, SplineKnotSide.Left))
                    return false;
            }
            return true;
        }

        bool Matches(double t, SplineKnotSide side)
        {
            var uv = chart.WrapForEvaluation(parameterCurve.Evaluate(t, side));
            Point3d lifted;
            try
            {
                lifted = surface.Evaluate(uv.X, uv.Y);
            }
            catch (ArgumentOutOfRangeException)
            {
                return false;
            }
            var expected = spatial.Evaluate(t, side);
            if (collapsedStart is { } start)
            {
                var rounding = 16 * (double.BitIncrement(1) - 1) * Math.Max(start.MaximumMagnitude, expected.MaximumMagnitude);
                if (expected.OffsetFrom(start).Length > rounding)
                    return false;
            }
            return lifted.OffsetFrom(expected).Length <= tolerance;
        }
    }

    private static BSplineCurve2d Segment(ParameterInterval range, Point2d a, Point2d b)
    {
        if (!IsFinite(a) || !IsFinite(b))
            throw new ArithmeticException("The parameter curve exceeds the finite range.");
        return new(1, [a, b], [range.Min, range.Min, range.Max, range.Max]);
    }

    private static bool IsFinite(Point2d point) => double.IsFinite(point.X) && double.IsFinite(point.Y);
}
