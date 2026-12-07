// Adapts SolidCore's G1R basis growth in surface/offset_surface.rs.

namespace TedToolkit.Geometry;

internal sealed partial record OffsetBasisExtension(BSplineSurface Original, BSplineSurface? Extended, Bounds2d SourceDomain,
    bool PeriodicU, bool PeriodicV, SurfaceBoundarySides SingularSides, AnalyticRevolutionExtension? Analytic,
    bool IsAnalyticallyExtended = false, ParameterInterval? ClosedRotation = null)
{
    internal Bounds2d ActiveDomain => Extended is { } extended ? Domain(extended) : SourceDomain;

    internal static OffsetBasisExtension Create(ISurface3d basis, SurfaceBoundarySides? singularSides,
        AnalyticRevolutionExtension? analytic = null)
    {
        var spline = basis switch
        {
            BSplineSurface cartesian => cartesian,
            BallPatchSurface3d ball => ball.Spline,
            HomogeneousBSplineSurface homogeneous => ReadCartesian(homogeneous),
            _ => throw new NotSupportedException("The offset basis does not supply a spline for ruled continuation."),
        };
        return new(spline, null, Domain(spline), spline.IsPeriodic(SurfaceParameterAxis.U), spline.IsPeriodic(SurfaceParameterAxis.V),
            singularSides ?? spline.FindSingularities(), analytic);
    }

    internal Point2d Map(Point2d parameter) => new(MapAxis(parameter.X, true), MapAxis(parameter.Y, false));

    internal double MapAxis(double parameter, bool alongU)
    {
        var domain = alongU ? SourceDomain.U : SourceDomain.V;
        if (WrapDomain(alongU) is { } periodic)
            return periodic.Wrap(parameter);
        if (domain.Contains(parameter))
            return parameter;
        var side = Side(alongU, parameter < domain.Min);
        return (SingularSides & side) != 0 ? domain.Clamp(parameter) : parameter;
    }

    internal ParameterInterval? WrapDomain(bool alongU)
    {
        if (ClosedRotation is { } closed && Analytic!.AlongU == alongU)
            return closed;
        return (alongU ? PeriodicU : PeriodicV) ? (alongU ? SourceDomain.U : SourceDomain.V) : null;
    }

    internal OffsetBasisExtension Prepare(Bounds2d window, OffsetBasisExtensionMode mode)
    {
        var analytic = mode == OffsetBasisExtensionMode.ContinueAnalytically;
        if (analytic && Analytic is null)
            throw new NotSupportedException("Analytic continuation requires an offset created from a supported revolution.");
        var corners = new[] { window.Min, new(window.Min.X, window.Max.Y), new(window.Max.X, window.Min.Y), window.Max };
        var state = Extended is not null && analytic != IsAnalyticallyExtended
            ? this with { Extended = null, ClosedRotation = null, IsAnalyticallyExtended = false } : this;
        foreach (var corner in corners)
        {
            var have = state.ActiveDomain;
            if (have.Contains(corner))
                continue;
            var target = state.Map(corner);
            if (have.Contains(target))
                continue;
            state = mode switch
            {
                OffsetBasisExtensionMode.ContinueAnalytically => state.ExtendAnalytically(have, target),
                OffsetBasisExtensionMode.FromOriginal => state with { Extended = state.ExtendFromOriginal(have, target) },
                _ => state with { Extended = ExtendFromCurrent(state.Extended ?? Original, have, target) },
            };
            var active = state.ActiveDomain;
            if (!active.Contains(target) && !active.Contains(state.Map(target)))
                throw new ArithmeticException("The spline extension does not reach the requested point.");
        }
        return state;
    }

    private OffsetBasisExtension ExtendAnalytically(Bounds2d have, Point2d target)
    {
        var analytic = Analytic!;
        var rotateU = analytic.AlongU;
        var u = GrowAxis(SourceDomain.U, have.U, target.X, alongU: true);
        var v = GrowAxis(SourceDomain.V, have.V, target.Y, alongU: false);
        var turn = analytic.ClosedTurn(rotateU ? SourceDomain.U : SourceDomain.V);
        var rotation = rotateU ? u : v;
        var canClose = !(rotateU ? PeriodicU : PeriodicV) &&
            (SingularSides & (Side(rotateU, true) | Side(rotateU, false))) == 0;
        var close = canClose && (ClosedRotation.HasValue || rotation.Length >= turn.Domain.Length);
        if (close)
        {
            if (rotateU)
                u = turn.Domain;
            else
                v = turn.Domain;
        }
        var spline = analytic.Extend(Original, new(u, v), close);
        var active = Domain(spline);
        var width = rotateU ? active.Width : active.Height;
        return this with
        {
            Extended = spline,
            IsAnalyticallyExtended = true,
            ClosedRotation = canClose && (close || width >= turn.Domain.Length) ? turn.Domain : null,
        };
    }

    private BSplineSurface ExtendFromOriginal(Bounds2d have, Point2d target)
    {
        var u = GrowAxis(SourceDomain.U, have.U, target.X, alongU: true);
        var v = GrowAxis(SourceDomain.V, have.V, target.Y, alongU: false);
        // SolidCore extends toward the low corner and then the high corner,
        // processing U before V at each corner.
        var surface = Original;
        ExtendCorner(ref surface, new(u.Min, v.Min));
        ExtendCorner(ref surface, new(u.Max, v.Max));
        return surface;
    }

    private ParameterInterval GrowAxis(ParameterInterval original, ParameterInterval have, double target, bool alongU)
    {
        if (alongU ? PeriodicU : PeriodicV)
            return have;
        var low = (SingularSides & Side(alongU, true)) == 0 ? Math.Min(have.Min, Reach(original.Min, -original.Length, target)) : have.Min;
        var high = (SingularSides & Side(alongU, false)) == 0 ? Math.Max(have.Max, Reach(original.Max, original.Length, target)) : have.Max;
        return new(low, high);

        static double Reach(double end, double step, double target)
        {
            var next = end + step;
            for (var scale = 1; scale < 1_000_000 && (next - target) * Math.Sign(step) < 0; )
            {
                scale *= 2;
                next = end + step * scale;
            }
            return next;
        }
    }

    private static BSplineSurface ExtendFromCurrent(BSplineSurface surface, Bounds2d have, Point2d target)
    {
        var extra = new Point2d(Beyond(have.U, target.X), Beyond(have.V, target.Y));
        try
        {
            ExtendCorner(ref surface, extra);
        }
        catch (ArithmeticException)
        {
            ExtendCorner(ref surface, target);
        }
        return surface;

        static double Beyond(ParameterInterval domain, double value) => value < domain.Min ? value - domain.Length :
            value > domain.Max ? value + domain.Length : value;
    }

    private static void ExtendCorner(ref BSplineSurface surface, Point2d point)
    {
        if (!(Math.Abs(point.X) <= 1e12 && Math.Abs(point.Y) <= 1e12))
            throw new ArithmeticException("The ruled extension parameter exceeds the supported range.");
        ExtendAxis(ref surface, point.X, SurfaceParameterAxis.U);
        ExtendAxis(ref surface, point.Y, SurfaceParameterAxis.V);
    }

    private static void ExtendAxis(ref BSplineSurface surface, double target, SurfaceParameterAxis axis)
    {
        var (low, high) = axis == SurfaceParameterAxis.U ? surface.DomainU : surface.DomainV;
        while (target < low || target > high)
        {
            // NLib adds at most 90 percent of the current interval per step.
            // For a rational net each added row changes the next ruled generator.
            var increment = .9 * (high - low);
            var next = target < low ? Math.Max(target, low - increment) : Math.Min(target, high + increment);
            if (!(next < low || next > high))
                throw new ArithmeticException("The next ruled extension step cannot be represented.");
            surface = surface.ExtendToParameter(next, axis, SurfaceExtensionMode.Ruled);
            (low, high) = axis == SurfaceParameterAxis.U ? surface.DomainU : surface.DomainV;
        }
    }

    private static BSplineSurface ReadCartesian(HomogeneousBSplineSurface spline)
    {
        if (spline.DegreeU == 0 || spline.DegreeV == 0)
            throw new NotSupportedException("A ruled spline extension requires positive degrees in both axes.");
        var controls = spline.ControlPoints;
        var points = new Point3d[controls.Length];
        var weights = new double[controls.Length];
        var sign = Math.Sign(controls[0].Weight);
        for (var i = 0; i < controls.Length; i++)
        {
            var control = controls[i];
            var weight = sign * control.Weight;
            if (!(weight > 0))
                throw new NotSupportedException("A ruled spline extension requires homogeneous weights of one nonzero sign.");
            var point = control.Numerator.Divide(control.Weight).AsPoint();
            if (!point.IsFinite)
                throw new ArithmeticException("A projected spline control exceeds the finite range.");
            points[i] = point;
            weights[i] = weight;
        }
        return BSplineSurface.CreateUnclamped(spline.DegreeU, spline.DegreeV, points, spline.KnotsU, spline.KnotsV, weights);
    }

    internal static Bounds2d Domain(BSplineSurface spline) =>
        new(spline.DomainU.Start, spline.DomainV.Start, spline.DomainU.End, spline.DomainV.End);

    internal static SurfaceBoundarySides Side(bool alongU, bool atStart) => alongU
        ? atStart ? SurfaceBoundarySides.MinimumU : SurfaceBoundarySides.MaximumU
        : atStart ? SurfaceBoundarySides.MinimumV : SurfaceBoundarySides.MaximumV;
}
