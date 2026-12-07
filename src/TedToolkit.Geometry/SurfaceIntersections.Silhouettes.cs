// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Solves the analytic cases of the normal/view equation in intersect/surface_silhouette.rs.

namespace TedToolkit.Geometry;

/// <summary>A silhouette branch in model space and in the original surface chart, with a common curve parameter.</summary>
/// <param name="Curve">The spatial silhouette curve.</param>
/// <param name="Parameters">The corresponding curve in surface parameters.</param>
public sealed record SurfaceSilhouetteSegment(ICurve3d Curve, ICurve2d Parameters);

public static partial class SurfaceIntersections
{
    /// <summary>Finds the one-dimensional silhouette branches of an analytic surface in a finite chart rectangle.</summary>
    /// <param name="surface">A plane, sphere, circular cylinder, or circular cone.</param>
    /// <param name="domain">The chart rectangle in the surface's original parameter units.</param>
    /// <param name="projection">A parallel view direction or a perspective eye point.</param>
    /// <param name="segments">The resulting spatial and UV curve pairs. An empty result can represent a wholly grazing surface.</param>
    /// <param name="cancellationToken">Cancels the calculation.</param>
    /// <returns>True when the surface, rectangle and view admit the analytic calculation.</returns>
    /// <remarks>Sphere branches are split where the angular chart would be discontinuous. Isolated point
    /// contacts and two-dimensional grazing regions do not contribute curve segments.</remarks>
    /// <exception cref="ArgumentNullException">The surface is null.</exception>
    /// <exception cref="OperationCanceledException">The cancellation token was canceled.</exception>
    public static bool TryGetSilhouetteCurves(ISurface3d surface, Bounds2d domain, PlaneProjection3d projection,
        out SurfaceSilhouetteSegment[] segments, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(surface);
        cancellationToken.ThrowIfCancellationRequested();
        segments = [];
        var perspective = projection.Kind == PlaneProjection3d.ProjectionKind.Perspective;
        var view = perspective ? projection.Auxiliary : projection.Axis;
        if (!(domain.IsBounded && double.IsFinite(domain.Min.X) && double.IsFinite(domain.Min.Y) &&
              double.IsFinite(domain.Max.X) && double.IsFinite(domain.Max.Y) &&
              domain.Width > 0 && double.IsFinite(domain.Width) && domain.Height > 0 && double.IsFinite(domain.Height) &&
              view.IsFinite && (perspective || projection.Kind == PlaneProjection3d.ProjectionKind.Parallel && view != default)))
            return false;
        if (surface is PlanarSurface3d)
            return true;
        if (domain.Width > Math.Tau * (1 + AngularRoundoff))
            return false;
        try
        {
            switch (surface)
            {
                case SphereSurface3d sphere when domain.Min.Y >= -Math.PI / 2 && domain.Max.Y <= Math.PI / 2:
                    segments = GetSphereSilhouettes(sphere, domain, view, perspective, cancellationToken);
                    return true;
                case CylinderSurface3d cylinder:
                    segments = GetRadialSilhouettes(cylinder, cylinder.Frame, cylinder.Radius, 0, domain, view, perspective);
                    return true;
                case ConeSurface3d cone:
                    segments = GetRadialSilhouettes(cone, cone.Frame, cone.RadiusAtOrigin, cone.Slope, domain, view, perspective);
                    return true;
                default:
                    return false;
            }
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    private static SurfaceSilhouetteSegment[] GetRadialSilhouettes(ISurface3d surface, Frame3d frame, double radius, double slope,
        Bounds2d domain, Vector3d view, bool perspective)
    {
        var local = perspective ? frame.ToLocal(view.AsPoint()).OffsetFrom(default) : frame.ToLocal(view);
        if (!local.IsFinite)
            throw new ArithmeticException("The view cannot be represented in the radial chart.");
        var scale = Math.Max(local.MaximumMagnitude, perspective ? radius : 0);
        if (scale == 0)
            return [];
        local = local.Divide(scale);
        // The cone normal is proportional to (cos(u), sin(u), -slope). In a perspective
        // view the terms containing the sample's axial height cancel.
        var right = slope * local.Z + (perspective ? radius / scale : 0);
        if (!double.IsFinite(right))
            throw new ArithmeticException("The silhouette equation exceeds the finite range.");
        var roots = new List<CircleCut>(2);
        AddCircularRoots(roots, right, local.X, local.Y);
        var result = new List<SurfaceSilhouetteSegment>();
        foreach (var root in SortCircleCuts(roots))
        {
            var u = LiftAngle(root.Angle, domain.U.Midpoint);
            // At a full-period seam retain one representative.
            if (domain.Width >= Math.Tau - AngularRoundoff && u >= domain.Max.X - AngularRoundoff)
                u -= Math.Tau;
            if (!SectionContains(domain.U, u))
                continue;
            u = domain.U.Clamp(u);
            var apex = slope == 0 ? double.PositiveInfinity : -radius / slope;
            if (apex > domain.Min.Y && apex < domain.Max.Y)
            {
                AddBranch(u, domain.Min.Y, apex);
                AddBranch(u, apex, domain.Max.Y);
            }
            else
                AddBranch(u, domain.Min.Y, domain.Max.Y);
        }
        return result.ToArray();

        void AddBranch(double u, double a, double b)
        {
            var first = surface.Evaluate(u, a);
            var last = surface.Evaluate(u, b);
            if (first == last || !last.OffsetFrom(first).IsFinite)
                throw new ArithmeticException("The spatial silhouette ruling cannot be represented.");
            result.Add(new(new LineSegment3d(first, last),
                new BSplineCurve2d(1, [new(u, a), new(u, b)], [0, 0, 1, 1])));
        }
    }

    private static SurfaceSilhouetteSegment[] GetSphereSilhouettes(SphereSurface3d sphere, Bounds2d domain, Vector3d view,
        bool perspective, CancellationToken cancellationToken)
    {
        var localView = perspective ? sphere.Frame.ToLocal(view.AsPoint()).OffsetFrom(default) : sphere.Frame.ToLocal(view);
        if (!localView.TryGetLengthAndDirection(out var length, out var axis))
        {
            if (perspective && localView == default)
                return [];
            throw new ArithmeticException("The view cannot be represented in the sphere chart.");
        }
        if (perspective && length <= sphere.Radius)
            return [];
        // In unit-sphere coordinates the parallel contour is a great circle. For
        // an eye at distance d, the contour plane has signed offset radius/d.
        var offset = perspective ? sphere.Radius / length : 0;
        if (perspective && double.IsPositiveInfinity(length))
        {
            var scale = localView.MaximumMagnitude;
            offset = (sphere.Radius / scale) / localView.Divide(scale).Length;
        }
        var radius = Math.Sqrt((1 - offset) * (1 + offset));
        if (!(radius > 0))
            return [];
        var center = axis.Scale(offset).AsPoint();
        if (!Frame3d.TryCreateFromStep(center, axis, default, out var localFrame))
            throw new ArithmeticException("The silhouette circle frame cannot be represented.");
        var unitCircle = new Circle3d(localFrame, radius);
        var worldCenter = sphere.Frame.ToWorld(center.OffsetFrom(default).Scale(sphere.Radius).AsPoint());
        var worldRadius = sphere.Radius * radius;
        if (!(worldRadius > 0) || !Frame3d.TryCreate(worldCenter, sphere.Frame.ToWorld(localFrame.XAxis),
                sphere.Frame.ToWorld(localFrame.YAxis), out var worldFrame))
            throw new ArithmeticException("The spatial silhouette circle cannot be represented.");
        var worldCircle = new Circle3d(worldFrame, worldRadius);
        var cuts = new List<CircleCut>();
        var wholeTurn = domain.Width >= Math.Tau - AngularRoundoff;
        AddMeridian(domain.Min.X, wholeTurn);
        if (!wholeTurn)
            AddMeridian(domain.Max.X, false);
        if (domain.Width > Math.PI)
            AddMeridian(domain.U.Midpoint, true);
        AddLatitude(domain.Min.Y);
        AddLatitude(domain.Max.Y);
        AddPole(-1);
        AddPole(1);
        var sections = ClipCircle(unitCircle, cuts, point =>
        {
            var radial = double.Hypot(point.X, point.Y);
            var longitude = LiftAngle(Math.Atan2(point.Y, point.X), domain.U.Midpoint);
            return (wholeTurn || radial <= AngularRoundoff || SectionContains(domain.U, longitude)) &&
                SectionContains(domain.V, Math.Atan2(point.Z, radial));
        });
        var result = new SurfaceSilhouetteSegment[sections.Arcs.Length];
        for (var i = 0; i < result.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var interval = sections.Arcs[i];
            var mid = unitCircle.Evaluate(interval.Midpoint);
            var near = LiftAngle(Math.Atan2(mid.Y, mid.X), domain.U.Midpoint);
            result[i] = new(new CircularArc3d(worldCircle, interval.Min, interval.Max),
                new SphereSilhouetteParameters(unitCircle, domain, interval, near));
        }
        return result;

        void AddMeridian(double u, bool split)
        {
            var (sin, cos) = Math.SinCos(u);
            var outward = new Vector3d(cos, sin, 0);
            var normal = new Vector3d(-sin, cos, 0);
            AddCircleCuts(cuts, unitCircle, new(default, normal), AngularRoundoff, split,
                p => p.OffsetFrom(default).Dot(outward) > AngularRoundoff);
        }

        void AddLatitude(double v) => AddCircularRoots(cuts, Math.Sin(v) - center.Z,
            radius * localFrame.XAxis.Z, radius * localFrame.YAxis.Z);

        void AddPole(double height)
        {
            var pole = new Point3d(0, 0, height);
            if (Math.Abs(pole.OffsetFrom(center).Dot(axis)) <= AngularRoundoff)
                cuts.Add(new(CircleAngle(unitCircle, pole), true));
        }
    }

    private static double LiftAngle(double angle, double near) =>
        angle + Math.Round((near - angle) / Math.Tau) * Math.Tau;

    private sealed class SphereSilhouetteParameters(Circle3d circle, Bounds2d domain, ParameterInterval interval, double near)
        : ICurve2d
    {
        public double DomainStart => interval.Min;
        public double DomainEnd => interval.Max;

        public Point2d Evaluate(double parameter, SplineKnotSide side) => EvaluateWithDerivative(parameter, side).Point;

        public (Point2d Point, Vector2d Derivative) EvaluateWithDerivative(double parameter, SplineKnotSide side)
        {
            if (!interval.Contains(parameter))
                throw new ArgumentOutOfRangeException(nameof(parameter));
            var jet = circle.EvaluateAngularJet(parameter);
            var p = jet.Position;
            var d = jet.FirstDerivative;
            var radial = double.Hypot(p.X, p.Y);
            var rate = double.Hypot(d.X, d.Y);
            var pole = radial <= AngularRoundoff && (parameter == interval.Min || parameter == interval.Max);
            var inward = parameter == interval.Max ? -1 : 1;
            var longitude = pole ? Math.Atan2(inward * d.Y, inward * d.X) : Math.Atan2(p.Y, p.X);
            var lat = pole ? Math.CopySign(Math.PI / 2, p.Z) : Math.Atan2(p.Z, radial);
            var uv = domain.Clamp(new(LiftAngle(longitude, near), lat));
            if (pole)
            {
                var dd = jet.SecondDerivative;
                return (uv, new((d.X * dd.Y - d.Y * dd.X) / (2 * rate * rate), -Math.CopySign(1, p.Z) * inward * rate));
            }

            var normalizedX = p.X / radial;
            var normalizedY = p.Y / radial;
            var radialRate = normalizedX * d.X + normalizedY * d.Y;
            return (uv, new((normalizedX * d.Y - normalizedY * d.X) / radial,
                (radial * d.Z - p.Z * radialRate) / (radial * radial + p.Z * p.Z)));
        }
    }
}
