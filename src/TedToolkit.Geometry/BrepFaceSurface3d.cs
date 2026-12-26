// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's surface/face_evaluation.rs.

namespace TedToolkit.Geometry;

/// <summary>A face's support evaluated in the modeled UV chart.</summary>
/// <remarks>Surface queries use the parameter rectangle. Topological trims and face-use orientation are separate.</remarks>
public sealed class BrepFaceSurface3d
{
    private const int MaximumProjectionSteps = 64;
    private const double Roundoff = 2.2204460492503131e-16;
    private readonly BSplineSurface _form;

    /// <summary>Reads the immutable support and parameter rectangle of a face.</summary>
    /// <param name="face">The source face.</param>
    /// <exception cref="ArgumentNullException">The face is null.</exception>
    public BrepFaceSurface3d(BrepFace face)
    {
        ArgumentNullException.ThrowIfNull(face);
        _form = face.NurbsForm;
        Domain = face.ModeledDomain ?? _form.ActiveSurfaceBounds;
        Label = face.SurfaceLabel;
        Plane = face.Plane;
        ProceduralBlend = face.ProceduralBlend;
        ProceduralSweep = face.ProceduralSweep;
    }

    /// <summary>Gets the modeled rectangle in the face's UV coordinates.</summary>
    public Bounds2d Domain { get; }

    /// <summary>Gets the label supplied with the face's spline chart, when present.</summary>
    public IBrepFaceLabel? Label { get; }

    /// <summary>Gets the exact offset definition when the face carries one. Face queries use the certified spline chart.</summary>
    public OffsetFaceDefinition? OffsetDefinition => Label as OffsetFaceDefinition;

    /// <summary>Gets the plane when the face is authored in its affine plane coordinates.</summary>
    public PlanarSurface3d? Plane { get; }

    /// <summary>Gets the certified procedural support when the face carries one.</summary>
    public ProceduralBlendSurface3d? ProceduralBlend { get; }

    /// <summary>Gets the retained sweep support in this face's chart, when present.</summary>
    public BrepSweepSurface3d? ProceduralSweep { get; }

    /// <summary>Creates an isoparametric curve on the modeled face rectangle in its original UV parameters.</summary>
    /// <remarks>On a retained sweep the curve also retains access to the exact definition.
    /// The parameter rectangle determines the curve's domain. Face trims can cut across this curve.</remarks>
    public SurfaceIsoCurve3d CreateIsoCurve(SurfaceParameterAxis fixedAxis, double parameter,
        SplineKnotSide fixedSide = SplineKnotSide.Right, bool clampFixedParameter = false)
    {
        if (ProceduralSweep is { } sweep)
            return new(sweep, fixedAxis, parameter, fixedSide, clampFixedParameter);
        var form = Domain == _form.ActiveSurfaceBounds ? _form : _form.Extract(Domain);
        return new(form, fixedAxis, parameter, fixedSide, clampFixedParameter);
    }

    /// <summary>Encloses the support over a positive rectangle within the modeled face domain.</summary>
    /// <param name="domain">The closed UV rectangle. The query does not clip to the face's trim loops.</param>
    /// <param name="bounds">Outward-rounded model bounds on success.</param>
    /// <returns>True for a finite planar or spline enclosure. Retained sweeps account for their form deviation.</returns>
    public bool TryGetCertifiedPieceBounds(Bounds2d domain, out Bounds3d bounds)
    {
        bounds = default;
        if (!(Domain.Min.X <= domain.Min.X && domain.Min.X < domain.Max.X && domain.Max.X <= Domain.Max.X &&
            Domain.Min.Y <= domain.Min.Y && domain.Min.Y < domain.Max.Y && domain.Max.Y <= Domain.Max.Y) ||
            ProceduralBlend is not null)
            return false;
        if (Plane is { } plane)
        {
            // An affine plane maps the UV rectangle into the convex hull of its corners.
            var p = new RoundedVector3d(plane.Origin) +
                new RoundedVector3d(plane.AxisU) * new RoundedInterval(domain.Min.X, domain.Max.X) +
                new RoundedVector3d(plane.AxisV) * new RoundedInterval(domain.Min.Y, domain.Max.Y);
            return CertifiedSplinePieceBounds.TryMakeBounds(p.X, p.Y, p.Z, out bounds);
        }
        var spline = ProceduralSweep?.NurbsForm ?? _form;
        if (!spline.TryGetCertifiedPieceBounds(domain, out var formBounds))
            return false;
        if (ProceduralSweep is not { } sweep)
        {
            bounds = formBounds;
            return true;
        }

        var allowance = new RoundedInterval(-sweep.FormDeviationBound, sweep.FormDeviationBound);
        return CertifiedSplinePieceBounds.TryMakeBounds(
            new RoundedInterval(formBounds.Min.X, formBounds.Max.X) + allowance,
            new RoundedInterval(formBounds.Min.Y, formBounds.Max.Y) + allowance,
            new RoundedInterval(formBounds.Min.Z, formBounds.Max.Z) + allowance, out bounds);
    }

    /// <summary>Evaluates the support in the face's original UV coordinates.</summary>
    /// <param name="parameters">Coordinates in the support's domain.</param>
    /// <returns>The point on the support.</returns>
    public Point3d Evaluate(Point2d parameters) => Evaluate(parameters, 0);

    /// <summary>Evaluates a point and allows a certified sweep form whose bound meets the tolerance.</summary>
    /// <param name="parameters">Coordinates in the face chart.</param>
    /// <param name="approximationTolerance">The nonnegative allowed form error. Zero selects the exact support.</param>
    public Point3d Evaluate(Point2d parameters, double approximationTolerance)
    {
        ValidateApproximationTolerance(approximationTolerance);
        var (u, v) = (parameters.X, parameters.Y);
        if (ProceduralSweep is { } sweep)
            return sweep.Evaluate(u, v, approximationTolerance);
        if (ProceduralBlend is { } blend)
            return blend.Evaluate(u, v);
        if (Plane is { } plane)
            return plane.Evaluate(u, v);
        return _form.Evaluate(u, v);
    }

    /// <summary>Evaluates the point and first partials in the face's original parameter units.</summary>
    /// <param name="parameters">Coordinates in the face chart.</param>
    /// <param name="approximationTolerance">The nonnegative allowed positional error for using a retained sweep's form.</param>
    public (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateWithDerivatives(
        Point2d parameters, double approximationTolerance = 0)
    {
        ValidateApproximationTolerance(approximationTolerance);
        var (u, v) = (parameters.X, parameters.Y);
        if (ProceduralSweep is { } sweep)
            return sweep.EvaluateWithDerivatives(u, v, approximationTolerance);
        var support = (ISurface3d?)ProceduralBlend ?? (ISurface3d?)Plane ?? _form;
        return support.EvaluateWithDerivatives(u, v);
    }

    /// <summary>Gets the normalized cross product of the U and V partials.</summary>
    /// <param name="parameters">Coordinates in the support's domain.</param>
    /// <param name="normal">The natural chart normal on success.</param>
    /// <returns>True when the partials define a normal.</returns>
    public bool TryGetNormal(Point2d parameters, out Vector3d normal)
    {
        var (_, du, dv) = EvaluateWithDerivatives(parameters);
        normal = default;
        return du.TryNormalizeDirection(out var directionU) && dv.TryNormalizeDirection(out var directionV) &&
            directionU.Cross(directionV).TryNormalizeDirection(out normal);
    }

    /// <summary>Projects a finite point from the midpoint of the face's modeled parameter rectangle.</summary>
    /// <param name="point">The position to project.</param>
    /// <param name="closest">The support point and its UV parameters when the local search converges.</param>
    /// <returns>True on convergence within 64 steps, or false on numerical failure.</returns>
    /// <remarks>A stationary saddle or maximum can restart the iteration in a direction of decreasing distance.</remarks>
    /// <exception cref="ArgumentException">The target is nonfinite.</exception>
    public bool TryGetClosestPoint(Point3d point, out BrepFaceSurfacePoint closest) =>
        TryGetClosestPoint(point, Domain.Midpoint, out closest);

    /// <summary>Projects a point locally onto the support, within the modeled rectangle.</summary>
    /// <param name="point">The finite point to project.</param>
    /// <param name="guess">A finite parameter guess, clamped to the modeled rectangle.</param>
    /// <param name="closest">The witness of the converged iteration.</param>
    /// <returns>True when the iteration converges. Degenerate or unsupported supports return false.</returns>
    /// <remarks>The result depends on the initial guess. The iteration is bounded to 64 steps.
    /// The solver uses the definition's position and first partials for retained procedural surfaces.
    /// For a blend, the Newton correction uses analytic second partials when available and local differences within a spline span otherwise.
    /// A retained sweep or a step without a usable curvature correction uses Gauss-Newton.
    /// If that step settles at a saddle, the search follows the bounded direction of negative curvature.</remarks>
    /// <exception cref="ArgumentException">The point or guess is nonfinite.</exception>
    public bool TryGetClosestPoint(Point3d point, Point2d guess, out BrepFaceSurfacePoint closest)
    {
        closest = default;
        if (!point.IsFinite)
            throw new ArgumentException("The point must be finite.", nameof(point));
        if (!double.IsFinite(guess.X) || !double.IsFinite(guess.Y))
            throw new ArgumentException("The parameter guess must be finite.", nameof(guess));
        var uRange = Domain.U;
        var vRange = Domain.V;
        var uv = new Point2d(uRange.Clamp(guess.X), vRange.Clamp(guess.Y));
        var last = double.PositiveInfinity;
        try
        {
            for (var step = 0; step < MaximumProjectionSteps; step++)
            {
                var jet = EvaluateThroughSecondOrder(uv);
                var offset = jet.Position.OffsetFrom(point);
                var su = jet.DerivativeU;
                var sv = jet.DerivativeV;
                var fu = offset.Dot(su);
                var fv = offset.Dot(sv);
                var guu = su.Dot(su);
                var guv = su.Dot(sv);
                var gvv = sv.Dot(sv);
                var a = guu + offset.Dot(jet.DerivativeUU);
                var b = guv + offset.Dot(jet.DerivativeUV);
                var c = gvv + offset.Dot(jet.DerivativeVV);
                var determinant = a * c - b * b;
                // The spline chart of a circle can leave a one-ulp positive remainder
                // in |Su|² + r·Suu on its axis. Treat a determinant within the rounding
                // error of the two dot products as unresolved and use the metric step.
                var uncertainty = 8 * Roundoff * (guu + Math.Abs(a - guu)) * (gvv + Math.Abs(c - gvv));
                var newton = a > 0 && determinant > uncertainty && double.IsFinite(determinant);
                var curvature = (A: a, B: b, C: c);
                if (!newton)
                {
                    (a, b, c) = (guu, guv, gvv);
                    determinant = a * c - b * b;
                }
                if (!(determinant > 0 && double.IsFinite(determinant)))
                    return false;

                var du = -(c * fu - b * fv) / determinant;
                var dv = -(a * fv - b * fu) / determinant;
                if (!double.IsFinite(du) || !double.IsFinite(dv))
                    return false;
                var next = new Point2d(uRange.Clamp(uv.X + du), vRange.Clamp(uv.Y + dv));
                var size = Math.Max(Math.Abs(next.X - uv.X) / (1 + Math.Abs(uv.X)),
                    Math.Abs(next.Y - uv.Y) / (1 + Math.Abs(uv.Y)));
                var settled = size <= 4 * Roundoff || (size <= Math.Sqrt(Roundoff) && size >= .5 * last);
                if (settled && !newton && LeaveProjectionSaddle(point, uv, jet, curvature) is { } descent)
                {
                    uv = descent;
                    last = double.PositiveInfinity;
                    continue;
                }
                uv = next;
                if (settled)
                {
                    var position = Evaluate(uv);
                    var distance = position.OffsetFrom(point).Length;
                    if (!double.IsFinite(distance))
                        return false;
                    closest = new(uv, position, distance);
                    return true;
                }
                last = size;
            }
        }
        catch (ArithmeticException)
        {
            return false;
        }
        return false;
    }

    // SolidCore surface/face_evaluation.rs::nearest and surface/surface_point_solve/p3.rs::leave_saddle_along.
    // The local face query uses a tight tolerance of zero. Compare falls in model units at the scale
    // of the target and support, so roundoff on a constant-distance meridian cannot start a new solve.
    private Point2d? LeaveProjectionSaddle(Point3d target, Point2d origin, SurfaceDerivatives3d jet,
        (double A, double B, double C) curvature)
    {
        var distance = jet.Position.OffsetFrom(target).Length;
        if (!(distance > 0 && double.IsFinite(distance)))
            return null;

        var fall = 1e-12 * (1 + target.MaximumMagnitude + distance);
        var (a, b, c) = curvature;
        var low = .5 * (a + c) - double.Hypot(.5 * (a - c), b);
        if (!(low < 0))
            return null;

        // Rotate the longer row of H − λI to obtain the eigenvector. At a scalar
        // multiple of the identity either direction works, and SolidCore starts in U.
        var first = new Vector2d(b, low - a);
        var second = new Vector2d(low - c, b);
        var firstLength = double.Hypot(first.X, first.Y);
        var secondLength = double.Hypot(second.X, second.Y);
        var direction = firstLength >= secondLength ? first : second;
        var length = Math.Max(firstLength, secondLength);
        if (!double.IsFinite(length))
            return null;
        var unit = length > 0 ? new Vector2d(direction.X / length, direction.Y / length) : new Vector2d(1, 0);
        var reach = jet.DerivativeU.Scale(unit.X).Add(jet.DerivativeV.Scale(unit.Y)).Length;
        if (!(reach > 0 && double.IsFinite(reach)))
            return null;

        var bestDistance = double.PositiveInfinity;
        Point2d? best = null;
        for (var sign = 1; sign >= -1; sign -= 2)
        {
            var du = sign * unit.X;
            var dv = sign * unit.Y;
            var far = 2 * distance / reach;
            if (du != 0)
                far = Math.Min(far, ((du > 0 ? Domain.Max.X : Domain.Min.X) - origin.X) / du);
            if (dv != 0)
                far = Math.Min(far, ((dv > 0 ? Domain.Max.Y : Domain.Min.Y) - origin.Y) / dv);
            if (!double.IsFinite(far) || -low * far * far <= 2 * fall * distance)
                continue;

            var ratio = .5 * (Math.Sqrt(5d) - 1);
            var candidate = Search(0, far);
            // The broad bracket may discard a sharper minimum next to the saddle.
            // Probe toward the origin until the best modeled improvement is negligible.
            var least = Math.Sqrt(2 * fall * distance / -low);
            var probe = far * ratio;
            var lowest = (Step: 0d, Gap: double.PositiveInfinity);
            for (var j = 0; j < 80 && probe > least; j++, probe *= ratio)
            {
                var gap = Gap(probe);
                if (gap < candidate.Gap - fall && gap < lowest.Gap)
                    lowest = (probe, gap);
            }
            if (lowest.Step > 0)
            {
                var local = Search(lowest.Step * ratio, Math.Min(lowest.Step / ratio, far));
                candidate = local.Gap <= lowest.Gap ? local : lowest;
            }
            if (candidate.Gap < distance - fall && candidate.Gap < bestDistance)
            {
                bestDistance = candidate.Gap;
                best = At(candidate.Step);
            }

            Point2d At(double step) => Domain.Clamp(new(origin.X + step * du, origin.Y + step * dv));

            double Gap(double step)
            {
                try
                {
                    return Evaluate(At(step)).OffsetFrom(target).Length;
                }
                catch (ArithmeticException)
                {
                    return double.PositiveInfinity;
                }
            }

            (double Step, double Gap) Search(double left, double right)
            {
                var x1 = right - ratio * (right - left);
                var x2 = left + ratio * (right - left);
                var f1 = Gap(x1);
                var f2 = Gap(x2);
                for (var i = 0; i < 80; i++)
                {
                    if (f1 <= f2)
                    {
                        right = x2;
                        (x2, f2) = (x1, f1);
                        x1 = right - ratio * (right - left);
                        f1 = Gap(x1);
                    }
                    else
                    {
                        left = x1;
                        (x1, f1) = (x2, f2);
                        x2 = left + ratio * (right - left);
                        f2 = Gap(x2);
                    }
                }
                return f1 <= f2 ? (x1, f1) : (x2, f2);
            }
        }
        return best;
    }

    private SurfaceDerivatives3d EvaluateThroughSecondOrder(Point2d uv)
    {
        if (ProceduralBlend is { } blend)
            return ReadBlendProjectionJet(blend, uv);
        if (ProceduralSweep is { } sweep)
        {
            var (position, du, dv) = sweep.EvaluateWithDerivatives(uv.X, uv.Y);
            return new(position, du, dv, default, default, default);
        }
        if (Plane is { } plane)
            return new(plane.Evaluate(uv.X, uv.Y), plane.AxisU, plane.AxisV, default, default, default);
        Span<Vector3d> partials = stackalloc Vector3d[5];
        var point = _form.EvaluateDerivatives(uv.X, uv.Y, 2, partials);
        return new(point, partials[2], partials[0], partials[4], partials[3], partials[1]);
    }

    private SurfaceDerivatives3d ReadBlendProjectionJet(ProceduralBlendSurface3d blend, Point2d uv)
    {
        if (blend.TryEvaluateJet(uv.X, uv.Y, out var jet))
            return jet;
        var (point, du, dv) = blend.EvaluateWithDerivatives(uv.X, uv.Y);
        var (duu, dvu) = ReadBlendPartialChanges(blend, uv, alongU: true);
        var (duv, dvv) = ReadBlendPartialChanges(blend, uv, alongU: false);
        return new(point, du, dv, duu, duv.Scale(.5).Add(dvu.Scale(.5)), dvv);
    }

    private (Vector3d ChangeU, Vector3d ChangeV) ReadBlendPartialChanges(ProceduralBlendSurface3d blend, Point2d uv, bool alongU)
    {
        var knots = alongU ? _form.KnotsU : _form.KnotsV;
        var degree = alongU ? _form.DegreeU : _form.DegreeV;
        var range = alongU ? Domain.U : Domain.V;
        var parameter = alongU ? uv.X : uv.Y;
        var span = SplineBasis.FindSpan(knots, degree, parameter);
        var low = Math.Max(range.Min, knots[span]);
        var high = Math.Min(range.Max, knots[span + 1]);
        var step = Math.Min((high - low) / 8, (1 + Math.Abs(parameter)) * 6.055454452393343e-6);
        var from = Math.Max(low, parameter - step);
        var to = Math.Min(high, parameter + step);
        // At an interior knot, do not evaluate a partial from the neighboring span.
        if (to == knots[span + 1] && to < knots[knots.Length - degree - 1])
            to = Math.BitDecrement(to);
        if (!(to > from))
            return default;

        try
        {
            var a = alongU ? blend.EvaluateWithDerivatives(from, uv.Y) : blend.EvaluateWithDerivatives(uv.X, from);
            var b = alongU ? blend.EvaluateWithDerivatives(to, uv.Y) : blend.EvaluateWithDerivatives(uv.X, to);
            var changeU = b.DerivativeU.Subtract(a.DerivativeU).Divide(to - from);
            var changeV = b.DerivativeV.Subtract(a.DerivativeV).Divide(to - from);
            return changeU.IsFinite && changeV.IsFinite ? (changeU, changeV) : default;
        }
        catch (ArithmeticException)
        {
            // The original sample can be regular even when a neighboring station fails.
            return default;
        }
    }

    private static void ValidateApproximationTolerance(double approximationTolerance)
    {
        if (!(approximationTolerance >= 0))
            throw new ArgumentOutOfRangeException(nameof(approximationTolerance));
    }
}

/// <summary>A point projection onto a face's support.</summary>
/// <param name="Parameters">The point's parameters in the chart used by the query.</param>
/// <param name="Position">The point on the surface.</param>
/// <param name="Distance">The Euclidean distance from the query point.</param>
public readonly record struct BrepFaceSurfacePoint(Point2d Parameters, Point3d Position, double Distance);
