// Adapts endpoint span selection in SolidCore's eval/spline.rs and nurbs/knots.rs. See NOTICE.

namespace TedToolkit.Geometry;

internal static partial class CertifiedSplinePartials
{
    internal static (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) ContinueBoundary(
        Net source, Point2d point, bool includeDerivatives, SplineKnotSide sideU = SplineKnotSide.Right,
        SplineKnotSide sideV = SplineKnotSide.Right)
    {
        var jet = ContinueBoundaryJet(source, point, includeDerivatives ? 1 : 0, sideU, sideV);
        return (jet.Position, jet.DerivativeU, jet.DerivativeV);
    }

    internal static SurfaceDerivatives3d ContinueBoundaryJet(Net source, Point2d point, int order,
        SplineKnotSide sideU, SplineKnotSide sideV)
    {
        Span<Partial> partials = stackalloc Partial[Count];
        // Outside the knots, de Boor blends need not be convex. The in-domain bounds
        // cannot certify such a result, so use only the scaled derivative values here.
        if (!TryEvaluateTensor(source, point, sideU, sideV, partials, order, certify: false, continueEnds: true))
            throw new ArithmeticException("The boundary span cannot be evaluated at these parameters.");
        return new(Read(partials, 0, 0, order).AsPoint(), Read(partials, 1, 0, order), Read(partials, 0, 1, order),
            Read(partials, 2, 0, order), Read(partials, 1, 1, order), Read(partials, 0, 2, order));

        static Vector3d Read(ReadOnlySpan<Partial> values, int u, int v, int order)
        {
            if (u + v > order)
                return default;
            var value = values[Index(u, v)].Value.ToVector();
            return value.IsFinite ? value : throw new ArithmeticException("The boundary continuation exceeds the finite coordinate range.");
        }
    }
}
