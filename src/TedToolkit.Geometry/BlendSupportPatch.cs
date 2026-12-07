// Adapts the support partial enclosures in SolidCore's blend/fillet_section/certificate.rs. See NOTICE.

using Interval = TedToolkit.Geometry.RoundedInterval;
using Vector = TedToolkit.Geometry.PlanarBlendSpine.EnclosedVector;

namespace TedToolkit.Geometry;

internal abstract class BlendSupportPatch
{
    internal abstract bool Contains(Interval u, Interval v);
    internal virtual int ReadContinuity(Interval u, Interval v) => int.MaxValue;
    internal abstract bool TryReadSeries<T>(T u, T v, out ContactSeriesVector<T> foot, out ContactSeriesVector<T> normal,
        bool requireNormal = true)
        where T : unmanaged, IContactSeries<T>;

    internal bool TryRead(IntervalTaylor u, IntervalTaylor v, out IntervalTaylorVector foot, out IntervalTaylorVector normal,
        bool requireNormal = true)
    {
        var valid = TryReadSeries(u, v, out var point, out var direction, requireNormal);
        foot = new(point.X, point.Y, point.Z);
        normal = new(direction.X, direction.Y, direction.Z);
        return valid;
    }

    internal static bool Supports(ISurface3d surface) =>
        surface is PlanarSurface3d or BSplineSurface or HomogeneousBSplineSurface or BallPatchSurface3d;

    internal static (bool AlongU, double Knot, int Continuity)[] ReadStationKnots(ISurface3d surface, int required, int maximum)
    {
        return surface switch
        {
            BSplineSurface spline => ReadKnots(spline.KnotsU, spline.DegreeU, spline.KnotsV, spline.DegreeV),
            HomogeneousBSplineSurface spline => ReadKnots(spline.KnotsU, spline.DegreeU, spline.KnotsV, spline.DegreeV),
            BallPatchSurface3d ball => ReadStationKnots(ball.Spline, required, maximum),
            _ => [],
        };

        (bool, double, int)[] ReadKnots(ReadOnlySpan<double> u, int degreeU, ReadOnlySpan<double> v, int degreeV)
        {
            var result = new List<(bool, double, int)>();
            Append(u, degreeU, true);
            Append(v, degreeV, false);
            return result.ToArray();

            void Append(ReadOnlySpan<double> knots, int degree, bool alongU)
            {
                if (degree <= required)
                    return;
                var end = knots.Length - degree - 1;
                for (var i = degree + 1; i < end;)
                {
                    var knot = knots[i];
                    var next = i + 1;
                    while (next < end && knots[next] == knot)
                        next++;
                    var continuity = degree - (next - i);
                    if (knot > knots[degree] && knot < knots[end] && continuity >= required && continuity < maximum)
                        result.Add((alongU, knot, continuity));
                    i = next;
                }
            }
        }
    }

    internal static BlendSupportPatch? Create(ISurface3d surface, Point2d parameter, Point3d origin, int continuity,
        ExactRoundBuilder.SupportKnotSide? pinned = null, bool continueAcrossKnot = false) =>
        Create(surface, parameter, origin, continuity, pinned is { AlongU: true } ? pinned : null,
            pinned is { AlongU: false } ? pinned : null, continueAcrossKnot, null);

    internal static BlendSupportPatch? CreateCell(ISurface3d surface, Point3d origin, int spanU, int spanV) =>
        Create(surface, default, origin, 0, null, null, false, (spanU, spanV));

    internal static BlendSupportPatch? CreateForDefinition(RollingBallSupport support, Point2d parameter, Point3d origin, int continuity,
        ExactRoundBuilder.SupportKnotSide? pinnedU = null, ExactRoundBuilder.SupportKnotSide? pinnedV = null)
    {
        var surface = support.Surface;
        var patch = Create(surface, parameter, origin, continuity, pinnedU, pinnedV, true, null);
        var domain = surface switch
        {
            BSplineSurface spline => spline.ActiveSurfaceBounds,
            HomogeneousBSplineSurface spline => new Bounds2d(spline.DomainU.Start, spline.DomainV.Start, spline.DomainU.End, spline.DomainV.End),
            BallPatchSurface3d ball => ball.Spline.ActiveSurfaceBounds,
            _ => (Bounds2d?)null,
        };
        return patch is not null && domain is { } bounds
            ? new DefinitionDomainPatch(patch, bounds, support.ContinuedSides, support.ConeAxis, origin)
            : patch;
    }

    private static BlendSupportPatch? Create(ISurface3d surface, Point2d parameter, Point3d origin, int continuity,
        ExactRoundBuilder.SupportKnotSide? pinnedU, ExactRoundBuilder.SupportKnotSide? pinnedV,
        bool continueAcrossKnot, (int U, int V)? cell)
    {
        var shift = Vector.From(origin);
        return surface switch
        {
            PlanarSurface3d plane => new Plane(Vector.From(plane.Origin) - shift, Vector.From(plane.AxisU), Vector.From(plane.AxisV)),
            BallPatchSurface3d ball => Create(ball.Spline, parameter, origin, continuity, pinnedU, pinnedV, continueAcrossKnot, cell),
            BSplineSurface spline => ReadSpline(spline.DegreeU, spline.DegreeV, spline.KnotsU, spline.KnotsV, parameter, continuity, pinnedU, pinnedV, continueAcrossKnot, cell,
                index =>
                {
                    var point = Vector.From(spline.ControlPoints[index]) - shift;
                    Interval weight = spline.Weights.IsEmpty ? 1 : spline.Weights[index];
                    return new(point.X * weight, point.Y * weight, point.Z * weight, weight);
                }),
            HomogeneousBSplineSurface spline => ReadSpline(spline.DegreeU, spline.DegreeV, spline.KnotsU, spline.KnotsV, parameter, continuity, pinnedU, pinnedV, continueAcrossKnot, cell,
                index =>
                {
                    var control = spline.ControlPoints[index];
                    var point = Vector.From(control.Numerator) - shift * control.Weight;
                    return new(point.X, point.Y, point.Z, control.Weight);
                }),
            _ => null,
        };
    }

    private static BlendSupportPatch? ReadSpline(int degreeU, int degreeV, ReadOnlySpan<double> knotsU,
        ReadOnlySpan<double> knotsV, Point2d parameter, int continuity, ExactRoundBuilder.SupportKnotSide? pinnedU,
        ExactRoundBuilder.SupportKnotSide? pinnedV, bool continueAcrossKnot, (int U, int V)? cell, Func<int, RoundedSplineControl> read)
    {
        if (cell is { } piece)
        {
            var domain = new Bounds2d(knotsU[piece.U], knotsV[piece.V], knotsU[piece.U + 1], knotsV[piece.V + 1]);
            return ReadCell(degreeU, degreeV, knotsU, knotsV, piece.U, piece.V, read, domain, false, false);
        }
        if (degreeU == 0 || degreeV == 0)
            return null;
        var us = pinnedU is { } uSide ? ReadPinnedSpan(knotsU, degreeU, uSide, continueAcrossKnot) :
            ReadSpans(knotsU, degreeU, parameter.X, continuity);
        var vs = pinnedV is { } vSide ? ReadPinnedSpan(knotsV, degreeV, vSide, continueAcrossKnot) :
            ReadSpans(knotsV, degreeV, parameter.Y, continuity);
        var box = new Bounds2d(us.Minimum, vs.Minimum, us.Maximum, vs.Maximum);
        if (!(box.Min.X < box.Max.X && box.Min.Y < box.Max.Y))
            return null;
        if (us.First == us.Last && vs.First == vs.Last)
            return knotsU[us.First] < knotsU[us.First + 1] && knotsV[vs.First] < knotsV[vs.First + 1]
                ? ReadCell(degreeU, degreeV, knotsU, knotsV, us.First, vs.First, read, box, pinnedU.HasValue, pinnedV.HasValue)
                : null;

        var cells = new List<Spline>(9);
        for (var u = us.First; u <= us.Last; u++)
        for (var v = vs.First; v <= vs.Last; v++)
        {
            if (knotsU[u] < knotsU[u + 1] && knotsV[v] < knotsV[v + 1])
                cells.Add(ReadCell(degreeU, degreeV, knotsU, knotsV, u, v, read, box, pinnedU.HasValue, pinnedV.HasValue));
        }
        return new SplineGroup(cells.ToArray(), box, us, vs);
    }

    private static KnotNeighborhood ReadSpans(
        ReadOnlySpan<double> knots, int degree, double parameter, int continuity)
    {
        var end = knots.Length - degree - 1;
        var span = SplineBasis.FindSpan(knots, degree, Math.Clamp(parameter, knots[degree], knots[end]));
        var lower = knots[span];
        var upper = knots[span + 1];
        var first = span;
        var last = span;
        KnotSmoothness incoming = new(lower, int.MaxValue);
        KnotSmoothness outgoing = new(upper, int.MaxValue);
        if (degree > continuity && lower > knots[degree])
        {
            var before = SplineBasis.FindSpan(knots, degree, lower, SplineKnotSide.Left);
            var smoothness = degree - (span - before);
            if (smoothness >= continuity)
            {
                first = before;
                incoming = new(lower, smoothness);
            }
        }
        if (degree > continuity && upper < knots[end])
        {
            var after = SplineBasis.FindSpan(knots, degree, upper);
            var smoothness = degree - (after - span);
            if (smoothness >= continuity)
            {
                last = after;
                outgoing = new(upper, smoothness);
            }
        }
        lower = knots[first];
        upper = knots[last + 1];
        // When the polynomial outside this group can differ, leave room for
        // the one-sided seed snapping performed by exact station evaluation.
        return new(first, last,
            lower == knots[degree] ? double.MinValue : lower + 2e-9 * (1 + Math.Abs(lower)),
            upper == knots[end] ? double.MaxValue : upper - 2e-9 * (1 + Math.Abs(upper)), incoming, outgoing);
    }

    private static KnotNeighborhood ReadPinnedSpan(ReadOnlySpan<double> knots, int degree, ExactRoundBuilder.SupportKnotSide pin,
        bool continueAcrossKnot)
    {
        var span = SplineBasis.FindSpan(knots, degree, pin.Knot, pin.Side);
        var lower = knots[span];
        var upper = knots[span + 1];
        var room = 2e-9 * (1 + Math.Abs(pin.Knot));
        var minimum = lower == knots[degree] ? double.MinValue : lower + (pin.Side == SplineKnotSide.Right ? -room : room);
        var maximum = upper == knots[knots.Length - degree - 1] ? double.MaxValue : upper + (pin.Side == SplineKnotSide.Left ? room : -room);
        if (continueAcrossKnot)
        {
            // Continue only through this line into the adjacent cell.
            var opposite = pin.Side == SplineKnotSide.Left ? SplineKnotSide.Right : SplineKnotSide.Left;
            var adjacent = SplineBasis.FindSpan(knots, degree, pin.Knot, opposite);
            if (pin.Side == SplineKnotSide.Left)
                maximum = knots[adjacent + 1];
            else
                minimum = knots[adjacent];
        }
        return new(span, span, minimum, maximum, new(lower, int.MaxValue), new(upper, int.MaxValue));
    }

    private static Spline ReadCell(int degreeU, int degreeV, ReadOnlySpan<double> knotsU, ReadOnlySpan<double> knotsV,
        int spanU, int spanV, Func<int, RoundedSplineControl> read, Bounds2d box, bool pinnedU, bool pinnedV)
    {
        var countU = knotsU.Length - degreeU - 1;
        var countV = knotsV.Length - degreeV - 1;
        var startU = knotsU[spanU];
        var endU = knotsU[spanU + 1];
        var startV = knotsV[spanV];
        var endV = knotsV[spanV + 1];

        var controls = new RoundedSplineControl[(degreeU + 1) * (degreeV + 1)];
        var firstU = spanU - degreeU;
        var firstV = spanV - degreeV;
        for (var i = 0; i <= degreeU; i++)
        for (var j = 0; j <= degreeV; j++)
            controls[i * (degreeV + 1) + j] = read((firstU + i) * countV + firstV + j);
        controls = BSplineSurface.ExtractAxis(controls, degreeU + 1, degreeV + 1, firstU, knotsU, startU, endU, true);
        controls = BSplineSurface.ExtractAxis(controls, degreeU + 1, degreeV + 1, firstV, knotsV, startV, endV, false);

        var part = new Bounds2d(
            pinnedU ? box.Min.X : startU == knotsU[degreeU] ? double.MinValue : startU,
            pinnedV ? box.Min.Y : startV == knotsV[degreeV] ? double.MinValue : startV,
            pinnedU ? box.Max.X : endU == knotsU[countU] ? double.MaxValue : endU,
            pinnedV ? box.Max.Y : endV == knotsV[countV] ? double.MaxValue : endV);
        return new Spline(controls, degreeU + 1, degreeV + 1, new(startU, startV, endU, endV), box, part);
    }

    private static bool IsInside(Bounds2d box, Interval u, Interval v) =>
        u.Low > box.Min.X && u.High < box.Max.X && v.Low > box.Min.Y && v.High < box.Max.Y;

    private sealed class DefinitionDomainPatch(BlendSupportPatch patch, Bounds2d domain, SurfaceBoundarySides continued,
        Frame3d? cone, Point3d origin) : BlendSupportPatch
    {
        internal override bool Contains(Interval u, Interval v)
        {
            if (!patch.Contains(u, v))
                return false;
            var outside = Side(u.Low < domain.Min.X, SurfaceBoundarySides.MinimumU) |
                Side(u.High > domain.Max.X, SurfaceBoundarySides.MaximumU) |
                Side(v.Low < domain.Min.Y, SurfaceBoundarySides.MinimumV) |
                Side(v.High > domain.Max.Y, SurfaceBoundarySides.MaximumV);
            if ((outside & ~continued) != SurfaceBoundarySides.None)
                return false;
            if (outside == SurfaceBoundarySides.None || cone is not { } axis)
                return true;

            // Include the path back to the chart boundary. A footprint on the
            // opposite nappe can be away from the axis while that path meets it.
            var backU = u.Hull(Math.Clamp(u.Low, domain.Min.X, domain.Max.X)).Hull(Math.Clamp(u.High, domain.Min.X, domain.Max.X));
            var backV = v.Hull(Math.Clamp(v.Low, domain.Min.Y, domain.Max.Y)).Hull(Math.Clamp(v.High, domain.Min.Y, domain.Max.Y));
            if (!patch.TryRead(backU, backV, out var foot, out _, requireNormal: false))
                return false;
            var axisOrigin = Vector.From(axis.Origin) - Vector.From(origin);
            var radial = (foot.Read(0) - axisOrigin).Cross(Vector.From(axis.ZAxis));
            return radial.SquaredLength.Low > 0;
        }

        internal override int ReadContinuity(Interval u, Interval v) => patch.ReadContinuity(u, v);

        internal override bool TryReadSeries<T>(T u, T v, out ContactSeriesVector<T> foot, out ContactSeriesVector<T> normal,
            bool requireNormal)
        {
            foot = normal = default;
            return Contains(u.Constant, v.Constant) && patch.TryReadSeries(u, v, out foot, out normal, requireNormal);
        }

        private static SurfaceBoundarySides Side(bool outside, SurfaceBoundarySides side) => outside ? side : SurfaceBoundarySides.None;
    }

    private readonly record struct KnotSmoothness(double Parameter, int Order)
    {
        internal int Read(Interval range) => range.Low <= Parameter && Parameter <= range.High ? Order : int.MaxValue;
    }

    private readonly record struct KnotNeighborhood(int First, int Last, double Minimum, double Maximum,
        KnotSmoothness Incoming, KnotSmoothness Outgoing)
    {
        internal int Read(Interval range) => Math.Min(Incoming.Read(range), Outgoing.Read(range));
    }

    private sealed class SplineGroup(Spline[] cells, Bounds2d box, KnotNeighborhood alongU, KnotNeighborhood alongV) : BlendSupportPatch
    {
        internal override bool Contains(Interval u, Interval v) => IsInside(box, u, v);
        internal override int ReadContinuity(Interval u, Interval v) => Math.Min(alongU.Read(u), alongV.Read(v));

        internal override bool TryReadSeries<T>(T u, T v, out ContactSeriesVector<T> foot, out ContactSeriesVector<T> normal,
            bool requireNormal)
        {
            foot = normal = default;
            if (!Contains(u.Constant, v.Constant))
                return false;
            var found = false;
            foreach (var cell in cells)
            {
                var area = cell.Area;
                Interval x = new(Math.Max(u.Constant.Low, area.Min.X), Math.Min(u.Constant.High, area.Max.X));
                Interval y = new(Math.Max(v.Constant.Low, area.Min.Y), Math.Min(v.Constant.High, area.Max.Y));
                if (x.Low > x.High || y.Low > y.High)
                    continue;
                if (!cell.TryReadSeries(u.WithConstant(x), v.WithConstant(y), out var point, out var direction, requireNormal))
                    return false;
                foot = found ? foot.Hull(point) : point;
                normal = found ? normal.Hull(direction) : direction;
                found = true;
            }
            return found;
        }
    }

    private sealed class Plane(Vector origin, Vector uAxis, Vector vAxis) : BlendSupportPatch
    {
        private readonly Vector _normal = uAxis.Cross(vAxis).Normalize();

        internal override bool Contains(Interval u, Interval v) => true;

        internal override bool TryReadSeries<T>(T u, T v, out ContactSeriesVector<T> foot, out ContactSeriesVector<T> normal,
            bool requireNormal)
        {
            foot = (ContactSeriesVector<T>)origin + (ContactSeriesVector<T>)uAxis * u + (ContactSeriesVector<T>)vAxis * v;
            normal = _normal;
            return (!requireNormal || _normal.IsFinite) && foot.Constant.IsFinite;
        }
    }

    private sealed class Spline(RoundedSplineControl[] controls, int countU, int countV, Bounds2d span, Bounds2d box, Bounds2d area)
        : BlendSupportPatch
    {
        private readonly Interval _widthU = (Interval)span.Max.X - span.Min.X;
        private readonly Interval _widthV = (Interval)span.Max.Y - span.Min.Y;
        private readonly RoundedSplineControl[] _partialU = Differentiate(controls, countU, countV,
            (Interval)(countU - 1) / ((Interval)span.Max.X - span.Min.X), alongU: true);
        private readonly RoundedSplineControl[] _partialV = Differentiate(controls, countU, countV,
            (Interval)(countV - 1) / ((Interval)span.Max.Y - span.Min.Y), alongU: false);

        internal Bounds2d Area => area;

        internal override bool Contains(Interval u, Interval v) => IsInside(box, u, v);

        internal override bool TryReadSeries<T>(T u, T v, out ContactSeriesVector<T> foot, out ContactSeriesVector<T> normal,
            bool requireNormal)
        {
            foot = normal = default;
            var x = (u - T.FromInterval(span.Min.X)) / T.FromInterval(_widthU);
            var y = (v - T.FromInterval(span.Min.Y)) / T.FromInterval(_widthV);
            var p = Evaluate(controls, countU, countV, x, y);
            if (!(p.Weight.Constant.Low > 0 || p.Weight.Constant.High < 0))
                return false;
            foot = p.Point / p.Weight;
            if (!requireNormal)
                return foot.Constant.IsFinite;
            if (countU == 1 || countV == 1)
                return false;
            var du = Evaluate(_partialU, countU - 1, countV, x, y);
            var dv = Evaluate(_partialV, countU, countV - 1, x, y);
            // The shared 1/w factors of the projected tangents cancel in the normal.
            var cross = (du.Point - foot * du.Weight).Cross(dv.Point - foot * dv.Weight);
            var squared = cross.SquaredLength();
            if (!(squared.Constant.Low > 0 && double.IsFinite(squared.Constant.High)))
                return false;
            normal = cross / squared.Sqrt();
            return foot.Constant.IsFinite;
        }

        private static Homogeneous<T> Evaluate<T>(RoundedSplineControl[] net, int u, int v, T x, T y)
            where T : unmanaged, IContactSeries<T>
        {
            Span<Homogeneous<T>> along = u <= 16 ? stackalloc Homogeneous<T>[u] : new Homogeneous<T>[u];
            Span<Homogeneous<T>> across = v <= 16 ? stackalloc Homogeneous<T>[v] : new Homogeneous<T>[v];
            for (var i = 0; i < u; i++)
            {
                for (var j = 0; j < v; j++)
                {
                    var control = net[i * v + j];
                    across[j] = new(new Vector(control.X, control.Y, control.Z), T.FromInterval(control.Weight));
                }
                along[i] = Collapse(across, y);
            }
            return Collapse(along, x);

            static Homogeneous<T> Collapse(Span<Homogeneous<T>> row, T t)
            {
                for (var n = row.Length - 1; n > 0; n--)
                for (var i = 0; i < n; i++)
                {
                    var a = row[i];
                    var b = row[i + 1];
                    row[i] = new(a.Point.Lerp(b.Point, t), a.Weight.Lerp(b.Weight, t));
                }
                return row[0];
            }
        }

        private static RoundedSplineControl[] Differentiate(RoundedSplineControl[] controls, int countU, int countV,
            Interval factor, bool alongU)
        {
            var width = countV - (alongU ? 0 : 1);
            var height = countU - (alongU ? 1 : 0);
            var stride = alongU ? countV : 1;
            var derivative = new RoundedSplineControl[width * height];
            for (var i = 0; i < height; i++)
            for (var j = 0; j < width; j++)
            {
                var index = i * countV + j;
                var a = controls[index];
                var b = controls[index + stride];
                derivative[i * width + j] = new((b.X - a.X) * factor, (b.Y - a.Y) * factor,
                    (b.Z - a.Z) * factor, (b.Weight - a.Weight) * factor);
            }
            return derivative;
        }

        private readonly record struct Homogeneous<T>(ContactSeriesVector<T> Point, T Weight) where T : unmanaged, IContactSeries<T>;
    }
}
