// Encloses the exact extrusion and revolution used by SolidCore's surface/surface/exact_pieces.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;
using Vector = TedToolkit.Geometry.PlanarBlendSpine.EnclosedVector;

namespace TedToolkit.Geometry;

internal sealed partial class OffsetSurfaceBox
{
    private sealed class SweepBox
    {
        private readonly PlacedRevolutionSurface3d? _revolution;
        private readonly CurveTaylorSpan[] _spans;
        private readonly ParameterInterval _domain;
        private readonly bool _unbounded;
        private readonly bool _profileInDomain;
        private readonly (Vector Point, Vector Direction)? _line;
        private readonly Vector _translation;
        private readonly Vector _axis;
        private readonly Vector _origin;

        private SweepBox(ICurve3d profile, Point3d origin, Vector3d translation, PlacedRevolutionSurface3d? revolution,
            ICurve2d? parameterCurve, ParameterInterval interval)
        {
            _revolution = revolution;
            _domain = new(profile.DomainStart, profile.DomainEnd);
            _unbounded = profile is Line3d || revolution is null && profile is (Circle3d or Ellipse3d);
            _profileInDomain = !_unbounded && IsProfileInDomain(parameterCurve, interval, _domain,
                alongU: revolution is not { ProfileParameterFirst: false });
            _translation = Vector.From(translation);
            var profileOrigin = revolution?.AxisOrigin ?? origin;
            if (profile is Line3d line)
            {
                _line = (Vector.From(line.Origin) - Vector.From(profileOrigin), Vector.From(line.Direction));
                _spans = [];
            }
            else
                _spans = CurveTaylorSpan.ReadSweepProfile(profile, profileOrigin);

            if (revolution is not null)
            {
                _axis = Vector.From(revolution.UnitAxis);
                var placement = revolution.Placement;
                var axis = Vector.From(profileOrigin);
                _origin = (Vector.From(placement.Origin) - Vector.From(origin)) +
                    Vector.From(placement.XAxis) * axis.X + Vector.From(placement.YAxis) * axis.Y +
                    Vector.From(placement.ZAxis) * axis.Z;
            }
        }

        internal static SweepBox? Create(ISurface3d basis, Point3d origin, ICurve2d? parameterCurve, ParameterInterval interval)
        {
            var box = basis switch
            {
                LinearExtrusionSurface3d extrusion => new SweepBox(extrusion.Profile, origin, extrusion.TranslationPerUnit,
                    null, parameterCurve, interval),
                PlacedRevolutionSurface3d revolution => new SweepBox(revolution.Profile, origin, default,
                    revolution, parameterCurve, interval),
                _ => null,
            };
            return box is not null && (box._line.HasValue || box._spans.Length != 0) ? box : null;
        }

        internal bool TryRead(IntervalTaylorVector uv, OffsetLayers layers, out IntervalTaylorVector offset, out bool singleCell)
        {
            offset = default;
            singleCell = false;
            var angleFirst = _revolution is { ProfileParameterFirst: false };
            var parameter = angleFirst ? uv.Y : uv.X;
            var sweep = angleFirst ? uv.X : uv.Y;
            var range = parameter[0];
            // Intersect two enclosures of the same coordinate. A proven chart
            // restriction keeps rounding at a finite profile endpoint in range.
            if (_profileInDomain)
                range = new(Math.Max(range.Low, _domain.Min), Math.Min(range.High, _domain.Max));
            if (!(range.Low <= range.High && double.IsFinite(range.Low) && double.IsFinite(range.High)))
                return false;

            IntervalTaylor sine = default;
            IntervalTaylor cosine = default;
            if (_revolution is not null && !sweep.TrySinCos(out sine, out cosine))
                return false;
            if (_line is { } line)
            {
                singleCell = true;
                return ReadOffset(line.Point + (IntervalTaylorVector)line.Direction * WithUnitRate(range), out offset);
            }

            var window = new ParameterInterval(range.Low, range.High);
            var inDomain = _unbounded || _domain.Contains(window.Min) && _domain.Contains(window.Max);
            if (!inDomain && _revolution?.ProfilePeriod is null)
                return false;
            ParameterInterval[] windows = inDomain ? [window] : PeriodicParameterMath.CoverWindow(window, _domain).ToArray();
            // A seam crossing or a snap strip permits a position bound, but the
            // original parameter has no single smooth branch across that window.
            var smooth = inDomain || windows.Length == 1 && (window.Max < _domain.Min || window.Min > _domain.Max) &&
                windows[0].Min > _domain.Min && windows[0].Max < _domain.Max;
            var count = 0;
            var hull = default(IntervalTaylorVector);
            foreach (var part in windows)
            {
                var begin = _unbounded ? 0 : FirstSpan(part.Min);
                for (var i = begin; i < _spans.Length; i++)
                {
                    var span = _spans[i];
                    if (!_unbounded && span.Domain.Min > part.Max)
                        break;
                    var lower = _unbounded ? part.Min : Math.Max(part.Min, span.Domain.Min);
                    var upper = _unbounded ? part.Max : Math.Min(part.Max, span.Domain.Max);
                    if (!span.TryRead(lower, upper, out var profile) || !Accumulate(profile))
                        return false;
                    if (lower <= 1 && 1 <= upper && span.TryReadAuthoredEnd(1, out var authoredEnd) && !Accumulate(authoredEnd))
                        return false;
                }
            }
            singleCell = smooth && count == 1;
            offset = hull;
            return count != 0;

            bool Accumulate(IntervalTaylorVector profile)
            {
                if (!ReadOffset(profile, out var value))
                    return false;
                hull = count++ == 0 ? value : new(hull.X.Hull(value.X), hull.Y.Hull(value.Y), hull.Z.Hull(value.Z));
                return true;
            }

            bool ReadOffset(IntervalTaylorVector profile, out IntervalTaylorVector value)
            {
                value = default;
                var tangent = profile.Derivative();
                if (!TryReadSection(Compose(profile, parameter), Compose(tangent, parameter), sweep, sine, cosine,
                        layers.HasOffset, out var point, out var normal))
                    return false;
                Interval distance = layers.First;
                if (layers.IsNested)
                {
                    // Probe the two chart directions on this profile span, before
                    // enclosing any neighboring spans or wrapped limits.
                    IntervalTaylor sinProbe = sine[0];
                    IntervalTaylor cosProbe = cosine[0];
                    sinProbe[1] = cosine[0];
                    cosProbe[1] = default(Interval) - sine[0];
                    if (!TryReadSection(profile, tangent, sweep[0], sine[0], cosine[0], true, out var ps, out var ns) ||
                        !TryReadSection(profile.Read(0), tangent.Read(0), WithUnitRate(sweep[0]), sinProbe, cosProbe,
                            true, out var pa, out var na))
                        return false;
                    if (!(angleFirst ? layers.TryResolve(pa, na, ps, ns, out distance) :
                            layers.TryResolve(ps, ns, pa, na, out distance)))
                        return false;
                }
                value = point + normal * distance;
                return value.Read(0).IsFinite;
            }
        }

        private static bool IsProfileInDomain(ICurve2d? curve, ParameterInterval interval, ParameterInterval domain, bool alongU)
        {
            switch (curve)
            {
                case Line2d line:
                    var origin = alongU ? line.Origin.X : line.Origin.Y;
                    var speed = alongU ? line.Direction.X : line.Direction.Y;
                    var start = speed >= 0 ? interval.Min : interval.Max;
                    var end = speed >= 0 ? interval.Max : interval.Min;
                    return IsAtLeast(origin, speed, start, domain.Min) && IsAtLeast(-origin, -speed, end, -domain.Max);
                case BSplineCurve2d spline:
                    foreach (var point in spline.ControlPoints)
                        if (!domain.Contains(alongU ? point.X : point.Y))
                            return false;
                    return true;
                case HomogeneousBSplineCurve2d spline:
                    var sign = Math.Sign(spline.ControlPoints[0].Weight);
                    if (sign == 0)
                        return false;
                    foreach (var point in spline.ControlPoints)
                    {
                        var weight = sign * point.Weight;
                        var numerator = sign * (alongU ? point.Numerator.X : point.Numerator.Y);
                        if (!(weight > 0) || !AtOrAboveBound(numerator, weight, domain.Min) ||
                            !AtOrAboveBound(-numerator, weight, -domain.Max))
                            return false;
                    }
                    return true;
                default:
                    return false;
            }

            static bool IsAtLeast(double origin, double speed, double parameter, double boundary)
            {
                var shift = SplineKnots.AddWithResidual(origin, -boundary, out var residual);
                if (!double.IsFinite(shift))
                    return false;
                return residual == 0 ? Nonnegative(Math.FusedMultiplyAdd(speed, parameter, shift == 0 ? 0 : shift)) :
                    ((Interval)speed * parameter + (Interval)shift + residual).Low >= 0;
            }

            static bool AtOrAboveBound(double numerator, double weight, double boundary) =>
                boundary == 0 ? numerator >= 0 : Nonnegative(Math.FusedMultiplyAdd(-boundary, weight, numerator));

            // A negative underflow in a fused difference retains its sign bit.
            static bool Nonnegative(double value) => !double.IsNaN(value) && !double.IsNegative(value);
        }

        private int FirstSpan(double parameter)
        {
            var low = 0;
            var high = _spans.Length;
            while (low < high)
            {
                var middle = low + (high - low) / 2;
                if (_spans[middle].Domain.Max < parameter)
                    low = middle + 1;
                else
                    high = middle;
            }
            return low;
        }

        private bool TryReadSection(IntervalTaylorVector profile, IntervalTaylorVector tangent, IntervalTaylor sweep,
            IntervalTaylor sine, IntervalTaylor cosine, bool requireNormal, out IntervalTaylorVector point,
            out IntervalTaylorVector normal)
        {
            normal = default;
            if (_revolution is not { } revolution)
            {
                point = profile + (IntervalTaylorVector)_translation * sweep;
                return point.Read(0).IsFinite && (!requireNormal || TryUnitNormal(tangent.Cross(_translation), out normal));
            }

            var rotated = Rotate(profile);
            point = Transform(rotated) + _origin;
            if (!point.Read(0).IsFinite)
                return false;
            if (!requireNormal)
                return true;

            var alongProfile = Transform(Rotate(tangent));
            var alongAngle = Transform(((IntervalTaylorVector)_axis).Cross(rotated));
            var cross = revolution.ProfileParameterFirst ? alongProfile.Cross(alongAngle) : alongAngle.Cross(alongProfile);
            return TryUnitNormal(cross, out normal);

            IntervalTaylorVector Rotate(IntervalTaylorVector value)
            {
                IntervalTaylorVector axis = _axis;
                return value * cosine + axis.Cross(value) * sine + axis * (axis.Dot(value) * ((Interval)1 - cosine));
            }

            IntervalTaylorVector Transform(IntervalTaylorVector value)
            {
                var placement = revolution.Placement;
                return (IntervalTaylorVector)Vector.From(placement.XAxis) * value.X +
                    (IntervalTaylorVector)Vector.From(placement.YAxis) * value.Y +
                    (IntervalTaylorVector)Vector.From(placement.ZAxis) * value.Z;
            }
        }

        private static IntervalTaylorVector Compose(IntervalTaylorVector value, IntervalTaylor parameter) =>
            new(ComposeAxis(value.X, parameter), ComposeAxis(value.Y, parameter), ComposeAxis(value.Z, parameter));

        private static IntervalTaylor ComposeAxis(IntervalTaylor value, IntervalTaylor parameter)
        {
            IntervalTaylor result = value[0];
            result[1] = value[1] * parameter[1];
            result[2] = value[2] * parameter[1].Square() + value[1] * parameter[2];
            return result;
        }
    }
}
