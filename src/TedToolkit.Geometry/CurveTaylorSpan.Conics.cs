// Adapts the conic derivatives in SolidCore's surface/surface/exact_pieces.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;
using Vector = TedToolkit.Geometry.PlanarBlendSpine.EnclosedVector;

namespace TedToolkit.Geometry;

internal sealed partial class CurveTaylorSpan
{
    private readonly ICurve3d? _conic;
    private readonly Point3d _shift;

    private CurveTaylorSpan(ICurve3d conic, Point3d shift)
    {
        Domain = new(conic.DomainStart, conic.DomainEnd);
        _conic = conic;
        _shift = shift;
        _derivatives = [];
    }

    internal static CurveTaylorSpan[] ReadLiftCurve(ICurve3d curve, ParameterInterval range, Point3d origin) =>
        curve switch
        {
            Line3d line => [CreateLine(range, Vector.From(line.Origin) - Vector.From(origin), Vector.From(line.Direction))],
            _ when ConicCurve2d.Supports(curve) => [new(curve, origin)],
            _ => Read(curve, range, origin, continuity: 0, includeEndpointSpans: true),
        };

    internal static CurveTaylorSpan[] ReadLiftParameters(ICurve2d curve, ParameterInterval range) =>
        curve switch
        {
            Line2d line => [CreateLine(range, new(line.Origin.X, line.Origin.Y, default),
                new(line.Direction.X, line.Direction.Y, default))],
            ConicCurve2d conic => [new(conic.Conic, default)],
            _ => ReadSeeds(curve, range, continuity: 0),
        };

    private static CurveTaylorSpan CreateLine(ParameterInterval range, Vector origin, Vector direction) =>
        new(range, [Weighted(origin + direction * range.Min, 1), Weighted(origin + direction * range.Max, 1)]);

    internal static CurveTaylorSpan[] ReadSweepProfile(ICurve3d profile, Point3d origin)
    {
        if (ConicCurve2d.Supports(profile))
            return [new(profile, origin)];
        if (profile is Polyline3d polyline)
            profile = polyline.ToBSplineCurve();
        return Read(profile, new(profile.DomainStart, profile.DomainEnd), origin, continuity: -1);
    }

    internal bool TryReadAuthoredEnd(double parameter, out IntervalTaylorVector value)
    {
        value = default;
        if (_conic is not EllipticalArc3d arc || parameter != 1)
            return false;
        IntervalTaylor angle = default;
        angle[1] = arc.SweepRadians;
        return TryReadAngular(arc.Ellipse.Frame, arc.Ellipse.XRadius, arc.Ellipse.YRadius,
            angle, arc.EndpointDirections.End, out value);
    }

    private bool TryReadConic(ICurve3d conic, Interval parameter, out IntervalTaylorVector value)
    {
        value = default;
        IntervalTaylor t = parameter;
        t[1] = 1;
        switch (conic)
        {
            case Circle3d circle:
                return TryReadAngular(circle.Frame, circle.Radius, circle.Radius, t, new(1, 0), out value);
            case CircularArc3d arc:
                return TryReadAngular(arc.Circle.Frame, arc.Circle.Radius, arc.Circle.Radius, t, new(1, 0), out value);
            case Ellipse3d ellipse:
                return TryReadAngular(ellipse.Frame, ellipse.XRadius, ellipse.YRadius, t, new(1, 0), out value);
            case EllipticalArc3d arc:
                return TryReadAngular(arc.Ellipse.Frame, arc.Ellipse.XRadius, arc.Ellipse.YRadius,
                    t * (Interval)arc.SweepRadians, arc.EndpointDirections.Start, out value);
            case Parabola3d parabola:
                value = Place(parabola.Frame, t.Square() * parabola.FocalDistance, t * parabola.FocalDistance * (Interval)2);
                break;
            case Hyperbola3d hyperbola when t.TrySinhCosh(out var sinh, out var cosh):
                value = Place(hyperbola.Frame, cosh * hyperbola.SemiAxis, sinh * hyperbola.SemiImaginaryAxis);
                break;
            default:
                return false;
        }
        return value.Read(0).IsFinite;
    }

    private bool TryReadAngular(Frame3d frame, double xRadius, double yRadius, IntervalTaylor angle,
        Vector2d start, out IntervalTaylorVector value)
    {
        value = default;
        if (!angle.TrySinCos(out var sine, out var cosine))
            return false;
        var x = cosine * start.X - sine * start.Y;
        var y = cosine * start.Y + sine * start.X;
        value = Place(frame, x * xRadius, y * yRadius);
        return value.Read(0).IsFinite;
    }

    private IntervalTaylorVector Place(Frame3d frame, IntervalTaylor x, IntervalTaylor y) =>
        (IntervalTaylorVector)(Vector.From(frame.Origin) - Vector.From(_shift)) +
        (IntervalTaylorVector)Vector.From(frame.XAxis) * x + (IntervalTaylorVector)Vector.From(frame.YAxis) * y;
}
