// Adapts offset_partials_over_parts and offset_crossed_knot_jumps in SolidCore's blend/fillet_section/offset_box.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;
using Vector = TedToolkit.Geometry.PlanarBlendSpine.EnclosedVector;

namespace TedToolkit.Geometry;

internal sealed partial class OffsetSurfaceBox
{
    private readonly ISurface3d _basis;
    private readonly OffsetLayers _layers;
    private readonly Point3d _origin;
    private readonly Axis? _u;
    private readonly Axis? _v;
    private readonly SweepBox? _sweep;
    private readonly PreparedBox? _prepared;
    private readonly Dictionary<(int U, int V), BlendSupportPatch> _cells = new();

    private OffsetSurfaceBox(ISurface3d basis, OffsetLayers layers, Point3d origin, Axis? u, Axis? v,
        SweepBox? sweep = null, PreparedBox? prepared = null) =>
        (_basis, _layers, _origin, _u, _v, _sweep, _prepared) = (basis, layers, origin, u, v, sweep, prepared);

    internal static OffsetSurfaceBox? Create(OffsetSurface3d offset, Point3d origin,
        ICurve2d? parameterCurve = null, ParameterInterval interval = default)
    {
        var layers = OffsetLayers.Read(offset, out var basis, out var extension);
        return CreateBasis(basis, layers, origin, parameterCurve, interval, extension is null ? null :
            new(extension, extension.Extended is { } spline ? CreateBasis(spline, layers, origin, null, default, null) : null));
    }

    private static OffsetSurfaceBox? CreateBasis(ISurface3d basis, OffsetLayers layers, Point3d origin,
        ICurve2d? parameterCurve, ParameterInterval interval, PreparedBox? prepared)
    {
        return basis switch
        {
            BSplineSurface spline => new(spline, layers, origin,
                new(spline.DegreeU, spline.KnotsU.ToArray()), new(spline.DegreeV, spline.KnotsV.ToArray()), prepared: prepared),
            HomogeneousBSplineSurface spline => new(spline, layers, origin,
                new(spline.DegreeU, spline.KnotsU.ToArray()), new(spline.DegreeV, spline.KnotsV.ToArray()), prepared: prepared),
            BallPatchSurface3d ball => CreateBasis(ball.Spline, layers, origin, parameterCurve, interval, prepared),
            PlanarSurface3d or CylinderSurface3d or ConeSurface3d or SphereSurface3d or TorusSurface3d =>
                new(basis, layers, origin, null, null),
            LinearExtrusionSurface3d or PlacedRevolutionSurface3d
                when SweepBox.Create(basis, origin, parameterCurve, interval) is { } sweep =>
                new(basis, layers, origin, null, null, sweep),
            _ => null,
        };
    }

    internal bool TryRead(IntervalTaylorVector uv, out IntervalTaylorVector offset, out bool singleCell, out bool clamped,
        out Vector? jumps, bool readJumps = true) => _prepared is { } prepared
        ? TryReadPrepared(prepared, uv, out offset, out singleCell, out clamped, out jumps, readJumps)
        : TryReadBasis(uv, out offset, out singleCell, out clamped, out jumps, readJumps);

    internal bool TryReadSplineWitness(IntervalTaylorVector uv, Point2d interior, out IntervalTaylorVector value)
    {
        value = default;
        if (_prepared is not null || _u is not { } u || _v is not { } v)
            return false;
        var spanU = SplineBasis.FindSpan(u.Knots, u.Degree, interior.X);
        var spanV = SplineBasis.FindSpan(v.Knots, v.Degree, interior.Y);
        var rangeU = uv.X[0];
        var rangeV = uv.Y[0];
        // A closed cell also encloses its one-sided boundary limits.
        if (rangeU.Low < u.Knots[spanU] || rangeU.High > u.Knots[spanU + 1] ||
            rangeV.Low < v.Knots[spanV] || rangeV.High > v.Knots[spanV + 1] ||
            ReadCell(spanU, spanV) is not { } cell ||
            !cell.TryRead(uv.X, uv.Y, out var point, out var normal, requireNormal: _layers.HasOffset) ||
            !TryResolveDistance(cell, rangeU, rangeV, out var distance))
            return false;
        value = point + normal * distance;
        return value.Read(0).IsFinite;
    }

    private bool TryReadBasis(IntervalTaylorVector uv, out IntervalTaylorVector offset, out bool singleCell, out bool clamped,
        out Vector? jumps, bool readJumps = true)
    {
        offset = default;
        jumps = null;
        if (_sweep is { } sweep)
        {
            clamped = false;
            return sweep.TryRead(uv, _layers, out offset, out singleCell);
        }
        if (_basis is CylinderSurface3d or ConeSurface3d or SphereSurface3d or TorusSurface3d)
        {
            singleCell = true;
            clamped = false;
            if (!TryReadRadial(uv, _layers.HasOffset, out var point, out var normal) ||
                !TryResolveDistance(null, uv.X[0], uv.Y[0], out var distance))
                return false;
            offset = point + normal * distance;
            return offset.Read(0).IsFinite;
        }
        var u = ReadParts(_u, uv.X[0]);
        var v = ReadParts(_v, uv.Y[0]);
        singleCell = u.Length == 1 && v.Length == 1;
        clamped = NeedsClamp(_u, uv.X[0]) || NeedsClamp(_v, uv.Y[0]);
        var found = false;
        foreach (var a in u)
        foreach (var b in v)
        {
            var cell = ReadCell(a.Span, b.Span);
            if (cell is null || !cell.TryRead(uv.X.WithConstant(a.Range), uv.Y.WithConstant(b.Range), out var point, out var normal,
                    requireNormal: _layers.HasOffset) || !TryResolveDistance(cell, a.Range, b.Range, out var distance))
                return false;
            var value = point + normal * distance;
            offset = found ? new(offset.X.Hull(value.X), offset.Y.Hull(value.Y), offset.Z.Hull(value.Z)) : value;
            found = true;
        }
        if (found && readJumps && !clamped &&
            TrySumJumps(_u, u, v, uv.X[1], alongU: true, out var first) &&
            TrySumJumps(_v, v, u, uv.Y[1], alongU: false, out var second))
            jumps = first + second;
        return found && offset.Read(0).IsFinite;
    }

    private bool TrySumJumps(Axis? axis, Part[] along, Part[] across, Interval rate, bool alongU, out Vector sum)
    {
        sum = default;
        if (axis is null)
            return true;
        for (var i = 1; i < along.Length; i++)
        {
            var before = along[i - 1];
            var after = along[i];
            var knot = before.Range.High;
            var multiplicity = after.Span - before.Span;
            // An inner offset depends on the basis curvature, which can jump at a C1 knot.
            if (multiplicity < axis.Degree - (_layers.IsNested ? 1 : 0))
                continue;
            if (multiplicity > axis.Degree)
                return false;
            if (!_layers.HasOffset)
                continue;
            // A knot included only for its endpoint limit contributes a jump
            // as well. A one-signed rate bounds the number of crossings by one.
            if (rate.Low <= 0 && rate.High >= 0)
                return false;
            Vector? jump = null;
            foreach (var part in across)
            {
                if (!TryDisplacement(before.Span, part, knot, alongU, out var left) ||
                    !TryDisplacement(after.Span, part, knot, alongU, out var right))
                    return false;
                var delta = right - left;
                jump = jump is { } hull ? new(hull.X.Hull(delta.X), hull.Y.Hull(delta.Y), hull.Z.Hull(delta.Z)) : delta;
            }
            if (jump is not { } enclosed || !enclosed.IsFinite)
                return false;
            sum += new Vector(Symmetric(enclosed.X), Symmetric(enclosed.Y), Symmetric(enclosed.Z));
        }
        return true;

        static Interval Symmetric(Interval value) => new(-value.Magnitude, value.Magnitude);
    }

    private bool TryDisplacement(int span, Part across, double knot, bool alongU, out Vector displacement)
    {
        var cell = alongU ? ReadCell(span, across.Span) : ReadCell(across.Span, span);
        var u = alongU ? (Interval)knot : across.Range;
        var v = alongU ? across.Range : (Interval)knot;
        displacement = default;
        if (cell is null || !cell.TryRead(u, v, out _, out var jet) || !TryResolveDistance(cell, u, v, out var distance))
            return false;
        displacement = jet.Read(0) * distance;
        return displacement.IsFinite;
    }

    private BlendSupportPatch? ReadCell(int u, int v)
    {
        if (_cells.TryGetValue((u, v), out var found))
            return found;
        var cell = BlendSupportPatch.CreateCell(_basis, _origin, u, v);
        if (cell is not null)
            _cells.Add((u, v), cell);
        return cell;
    }

    private static Part[] ReadParts(Axis? axis, Interval parameter)
    {
        if (axis is null)
            return [new(-1, parameter)];
        var knots = axis.Knots;
        var domain = axis.Domain;
        var lo = Math.Clamp(parameter.Low, domain.Low, domain.High);
        var hi = Math.Clamp(parameter.High, domain.Low, domain.High);
        var first = SplineBasis.FindSpan(knots, axis.Degree, lo, SplineKnotSide.Left);
        var last = SplineBasis.FindSpan(knots, axis.Degree, hi, SplineKnotSide.Right);
        var pieces = new List<Part>();
        for (var span = first; span <= last; span++)
        {
            if (knots[span] < knots[span + 1])
                pieces.Add(new(span, new(Math.Max(lo, knots[span]), Math.Min(hi, knots[span + 1]))));
        }
        return pieces.ToArray();
    }

    private static bool NeedsClamp(Axis? axis, Interval range) =>
        axis is not null && (range.Low < axis.Domain.Low || range.High > axis.Domain.High);

    private readonly record struct Part(int Span, Interval Range);

    private sealed record Axis(int Degree, double[] Knots)
    {
        internal Interval Domain => new(Knots[Degree], Knots[Knots.Length - Degree - 1]);
    }
}
