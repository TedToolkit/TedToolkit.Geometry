// Adapts the original and extended chart selection in SolidCore's exact_pieces.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;
using Vector = TedToolkit.Geometry.PlanarBlendSpine.EnclosedVector;

namespace TedToolkit.Geometry;

internal sealed partial class OffsetSurfaceBox
{
    private sealed record PreparedBox(OffsetBasisExtension Extension, OffsetSurfaceBox? Extra);
    private readonly record struct PreparedPart(IntervalTaylor Parameter, bool Outside);

    private bool TryReadPrepared(PreparedBox prepared, IntervalTaylorVector uv, out IntervalTaylorVector offset,
        out bool singleCell, out bool clamped, out Vector? jumps, bool readJumps)
    {
        offset = default;
        singleCell = false;
        clamped = false;
        jumps = null;
        var active = prepared.Extension.ActiveDomain;
        var map = !active.Contains(new(uv.X[0].Low, uv.Y[0].Low)) || !active.Contains(new(uv.X[0].High, uv.Y[0].High));
        var u = ReadAxis(prepared.Extension, uv.X, alongU: true, map, out var smoothU);
        var v = ReadAxis(prepared.Extension, uv.Y, alongU: false, map, out var smoothV);
        var one = smoothU && smoothV && u.Length == 1 && v.Length == 1;
        var found = false;
        foreach (var s in u)
        foreach (var t in v)
        {
            var box = (s.Outside || t.Outside) && prepared.Extra is { } extra ? extra : this;
            if (!box.TryReadBasis(new(s.Parameter, t.Parameter, default), out var value, out var cell, out var clipped,
                    out var knotJumps, readJumps && one))
                return false;
            offset = found ? new(offset.X.Hull(value.X), offset.Y.Hull(value.Y), offset.Z.Hull(value.Z)) : value;
            found = true;
            clamped |= clipped;
            if (one)
            {
                singleCell = cell;
                jumps = knotJumps;
            }
        }
        return found && offset.Read(0).IsFinite;
    }

    private static PreparedPart[] ReadAxis(OffsetBasisExtension extension, IntervalTaylor parameter, bool alongU, bool map, out bool smooth)
    {
        smooth = true;
        var range = parameter[0];
        if (!(range.Low <= range.High && double.IsFinite(range.Low) && double.IsFinite(range.High)))
            return [];
        var domain = alongU ? extension.SourceDomain.U : extension.SourceDomain.V;
        var wrap = extension.WrapDomain(alongU);
        var mappedSmooth = true;
        var parts = new List<PreparedPart>(3);
        if (range.Low < domain.Min)
            AddOutside(new(range.Low, Math.Min(range.High, domain.Min)), true);
        if (range.High >= domain.Min && range.Low <= domain.Max)
        {
            var low = Math.Max(range.Low, domain.Min);
            var high = Math.Min(range.High, domain.Max);
            if (wrap is { } periodic && map)
            {
                // Mapping the other axis can snap this coordinate to a seam.
                if (low > periodic.Min && low - periodic.Min < 1e-12)
                {
                    low = periodic.Min;
                    mappedSmooth = false;
                }
                if (high < periodic.Max && periodic.Max - high < 1e-12)
                {
                    high = periodic.Max;
                    mappedSmooth = false;
                }
            }
            parts.Add(new(parameter.WithConstant(new(low, high)), false));
        }
        if (range.High > domain.Max)
            AddOutside(new(Math.Max(range.Low, domain.Max), range.High), false);
        smooth = mappedSmooth;
        return parts.ToArray();

        void AddOutside(Interval outside, bool atStart)
        {
            if (wrap is { } periodic && map)
            {
                var window = new ParameterInterval(outside.Low, outside.High);
                var wrapped = PeriodicParameterMath.CoverWindow(window, periodic, snapLikeExtent: true).ToList();
                // An exact positive multiple can land at the upper endpoint
                // even when the modulo image just past it starts at the lower one.
                if (window.Length > 0)
                {
                    if (wrapped.Any(p => p.Min == periodic.Min) && !wrapped.Any(p => p.Max == periodic.Max))
                        wrapped.Add(new(periodic.Max));
                    else if (wrapped.Any(p => p.Max == periodic.Max) && !wrapped.Any(p => p.Min == periodic.Min))
                        wrapped.Add(new(periodic.Min));
                }
                var active = alongU ? extension.ActiveDomain.U : extension.ActiveDomain.V;
                // A chart that already contains more than one turn can still be
                // selected directly while the other axis stays in its range.
                var directLow = Math.Max(outside.Low, active.Min);
                var directHigh = Math.Min(outside.High, active.Max);
                if (directLow <= directHigh && (directLow < periodic.Min || directHigh > periodic.Max))
                    wrapped.Add(new(directLow, directHigh));
                mappedSmooth &= wrapped.Count == 1 && wrapped[0].Min > periodic.Min && wrapped[0].Max < periodic.Max;
                foreach (var piece in wrapped)
                    parts.Add(new(parameter.WithConstant(new(piece.Min, piece.Max)), true));
            }
            else if ((extension.SingularSides & OffsetBasisExtension.Side(alongU, atStart)) != 0)
                parts.Add(new((Interval)(atStart ? domain.Min : domain.Max), true));
            else
                parts.Add(new(parameter.WithConstant(outside), true));
        }
    }
}
