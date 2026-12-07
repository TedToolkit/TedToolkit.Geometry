// Adapts the normal expansion in solidcore/src/eval/pole.rs. See NOTICE.

namespace TedToolkit.Geometry;

using static CertifiedSplinePartials;

internal static class SplineDirectionalNormal
{
    internal static void ValidateQuery(Net source, double u, double v, double reach,
        SplineKnotSide sideU = SplineKnotSide.Right, SplineKnotSide sideV = SplineKnotSide.Right)
    {
        if (!(u >= source.KnotsU[source.DegreeU] && u <= source.EndU))
            throw new ArgumentOutOfRangeException(nameof(u));
        if (!(v >= source.KnotsV[source.DegreeV] && v <= source.EndV))
            throw new ArgumentOutOfRangeException(nameof(v));
        if (!(reach >= 0 && double.IsFinite(reach)))
            throw new ArgumentOutOfRangeException(nameof(reach));
        if (sideU is not (SplineKnotSide.Left or SplineKnotSide.Right))
            throw new ArgumentOutOfRangeException(nameof(sideU));
        if (sideV is not (SplineKnotSide.Left or SplineKnotSide.Right))
            throw new ArgumentOutOfRangeException(nameof(sideV));
    }

    internal static bool TryEvaluate(Net source, Point2d point, Vector2d direction, double reach,
        out Vector3d normal, out int leadingOrder)
    {
        normal = default;
        leadingOrder = -1;
        if (!IsDirection(direction))
            return false;
        var sideU = Side(direction.X);
        var sideV = Side(direction.Y);
        if (!TryClassify(source, point, reach, sideU, sideV, out var collapsed))
            return false;
        Span<Partial> partials = stackalloc Partial[Count];
        if (!CertifiedSplinePartials.TryEvaluate(source, point, sideU, sideV, partials))
            return false;
        return TryResolve(partials, direction, collapsed, point.X == source.EndU, point.Y == source.EndV,
            out normal, out leadingOrder);
    }

    internal static bool TryLimit(BSplineSurface surface, Point2d point, Vector2d direction,
        SurfaceSingularDirections collapsed, out Vector3d normal, out int leadingOrder)
    {
        normal = default;
        leadingOrder = -1;
        if (!IsDirection(direction))
            return false;
        Span<Partial> partials = stackalloc Partial[Count];
        if (!CertifiedSplinePartials.TryEvaluate(surface, point, Side(direction.X), Side(direction.Y), partials))
            return false;
        return TryExpand(partials, direction, collapsed, out normal, out leadingOrder);
    }

    internal static bool TryResolve(Span<Partial> partials, Vector2d direction, SurfaceSingularDirections collapsed,
        bool atEndU, bool atEndV, out Vector3d normal, out int leadingOrder)
    {
        if (collapsed != SurfaceSingularDirections.None)
            return TryExpand(partials, direction, collapsed, out normal, out leadingOrder);
        var found = TryRegularNormal(partials, atEndU, atEndV, out normal);
        leadingOrder = found ? 0 : -1;
        return found;
    }

    private static bool TryRegularNormal(ReadOnlySpan<Partial> partials, bool atEndU, bool atEndV, out Vector3d normal)
    {
        var u = partials[Index(1, 0)];
        var v = partials[Index(0, 1)];
        var cross = u.Value.Cross(v.Value);
        var length = cross.Length;
        var floor = u.Value.Length.Multiply(v.Value.Length).Multiply(ScaledNumber.From(1e-10));
        if (!length.MagnitudeWithin(floor) && !length.MagnitudeWithin(CrossError(u, v)))
        {
            normal = cross.Unit(length);
            return true;
        }

        // Match the ordinary evaluator's mixed-partial rule if the local cross is degenerate.
        var mixed = partials[Index(1, 1)];
        var reversed = ScaledNumber.From(-1);
        if (u.Value.Length.MagnitudeWithin(v.Value.Length))
        {
            if (atEndV)
                v = v with { Value = v.Value.Scale(reversed) };
            u = mixed;
        }
        else
        {
            if (atEndU)
                u = u with { Value = u.Value.Scale(reversed) };
            v = mixed;
        }
        cross = u.Value.Cross(v.Value);
        length = cross.Length;
        normal = default;
        if (length.MagnitudeWithin(CrossError(u, v)))
            return false;
        normal = cross.Unit(length);
        return true;
    }

    private static bool TryExpand(Span<Partial> partials, Vector2d direction, SurfaceSingularDirections collapsed,
        out Vector3d normal, out int leadingOrder)
    {
        normal = default;
        leadingOrder = -1;
        for (var order = 1; order <= Order; order++)
        {
            if ((collapsed & SurfaceSingularDirections.U) != 0)
                partials[Index(order, 0)] = default;
            if ((collapsed & SurfaceSingularDirections.V) != 0)
                partials[Index(0, order)] = default;
        }

        Span<Partial> du = stackalloc Partial[Order];
        Span<Partial> dv = stackalloc Partial[Order];
        Expand(partials, du, direction, derivativeU: 1);
        Expand(partials, dv, direction, derivativeU: 0);
        for (var order = 0; order < Order; order++)
        {
            var coefficient = default(ScaledVector3d);
            var error = default(ScaledNumber);
            for (var i = 0; i <= order; i++)
            {
                var a = du[i];
                var b = dv[order - i];
                coefficient = coefficient.Add(a.Value.Cross(b.Value));
                error = error.Add(CrossError(a, b));
            }
            var length = coefficient.Length;
            if (!length.MagnitudeWithin(Grow(error, 32)))
            {
                normal = coefficient.Unit(length);
                leadingOrder = order;
                return true;
            }
        }
        return false;
    }

    internal static bool IsDirection(Vector2d direction) =>
        double.IsFinite(direction.X) && double.IsFinite(direction.Y) && direction != default;

    internal static SplineKnotSide Side(double component) => component < 0 ? SplineKnotSide.Left : SplineKnotSide.Right;

    private static ScaledNumber CrossError(Partial a, Partial b)
    {
        var (sizeA, sizeB) = (a.Value.Length, b.Value.Length);
        return Grow(sizeA.Multiply(b.Error).Add(a.Error.Multiply(sizeB)).Add(a.Error.Multiply(b.Error))
            .Add(Roundoff(sizeA.Multiply(sizeB), 64)), 16);
    }

    private static void Expand(ReadOnlySpan<Partial> partials, Span<Partial> result, Vector2d direction, int derivativeU)
    {
        Span<ScaledNumber> uTerms = stackalloc ScaledNumber[Order];
        Span<ScaledNumber> vTerms = stackalloc ScaledNumber[Order];
        FillPowers(direction.X, uTerms);
        FillPowers(direction.Y, vTerms);
        for (var order = 0; order < Order; order++)
        {
            var sum = default(ScaledVector3d);
            var size = default(ScaledNumber);
            var error = default(ScaledNumber);
            for (var i = 0; i <= order; i++)
            {
                var j = order - i;
                var weight = uTerms[i].Multiply(vTerms[j]);
                var partial = partials[Index(i + derivativeU, j + 1 - derivativeU)];
                var term = partial.Value.Scale(weight);
                sum = sum.Add(term);
                size = size.Add(term.Length);
                error = error.Add(partial.Error.Multiply(Absolute(weight)));
            }
            result[order] = new(sum, Grow(error.Add(Roundoff(size, 24)), 16));
        }
    }

    private static void FillPowers(double component, Span<ScaledNumber> terms)
    {
        var scale = ScaledNumber.From(component);
        terms[0] = ScaledNumber.From(1);
        for (var i = 1; i < terms.Length; i++)
            terms[i] = terms[i - 1].Multiply(scale).Divide(ScaledNumber.From(i));
    }
}
