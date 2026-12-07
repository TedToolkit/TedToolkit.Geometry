namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed partial class SphereTorusSection
    {
        private readonly List<TorusBranchCut> _boundaries = [];
        private readonly List<TorusBranchCut> _knots = [];
        private readonly List<double> _turns = [];
        private readonly record struct TorusBranchCut(CircleCut Cut, int Branch, int SpherePole = 0);
        private readonly record struct TubeSample(double Tube, Point3d Point, Vector3d Tangent, bool Collapsed);

        private void TraceSections()
        {
            AddTurningCuts();
            _boundaries.Add(new(new(0, true), 0));
            if (_sweep < Math.Tau)
                _boundaries.Add(new(new(_sweep, false), 0));
            AddTubeCut(0, _boundaries, true);
            if (_tube < Math.Tau)
                AddTubeCut(_tube, _boundaries, false);
            for (var u = ConicSplineForm.QuarterTurn; u < _sweep; u += ConicSplineForm.QuarterTurn)
                _knots.Add(new(new(u, false), 0));
            for (var v = ConicSplineForm.QuarterTurn; v < _tube; v += ConicSplineForm.QuarterTurn)
                AddTubeCut(v, _knots, false);
            AddSphereCuts();
            TraceBranch(-1);
            TraceBranch(1);
        }

        private void AddTurningCuts()
        {
            // Use the radial distance from the projected sphere center to
            // the tube center as the polynomial variable. This keeps the
            // small discriminant near a common meridian representable.
            var difference = MeridianDifference;
            var axial = 2 * Small * Math.Abs(Level);
            Span<double> coefficients =
            [
                (axial - Math.Abs(difference)) * (axial + Math.Abs(difference)),
                -4 * Big * difference,
                4 * (Small - Big) * (Small + Big),
            ];
            Span<double> roots = stackalloc double[2];
            var count = PolynomialRoots.IsolateBounded(coefficients, MinimumStation, MaximumStation, roots);
            var events = new List<CircleCut>();
            foreach (var root in roots[..count])
                AddStationCuts(events, root, true);
            foreach (var pole in _sharedPoles)
            {
                var (sin, cos) = Math.SinCos(pole + _phase);
                if (sin != 0)
                    AddStationCuts(events, -Level * (cos / sin), true);
            }
            SnapRadialCuts(events, _sweep);
            foreach (var turn in SortCircleCuts(events))
            {
                _turns.Add(turn.Angle);
                _boundaries.Add(new(turn, 0));
            }
            // Include radial extrema as candidates for isolated contact.
            var extreme = CenterAngle;
            _boundaries.Add(new(new(NormalizeSectionAngle(extreme), false), 0));
            _boundaries.Add(new(new(NormalizeSectionAngle(extreme + Math.PI), false), 0));
        }

        private void AddTubeCut(double tube, List<TorusBranchCut> cuts, bool seam)
        {
            var (sin, cos) = PlanarConic.SinCos(tube + _phase);
            var radius = Math.FusedMultiplyAdd(Small, cos, Big);
            if (Math.Abs(radius) <= _roundoff / _scale)
                return;
            var target = Math.FusedMultiplyAdd(2 * Small * Level, sin, -MeridianDifference) / (2 * radius);
            var angles = new List<CircleCut>();
            AddStationCuts(angles, target, seam);
            foreach (var angle in angles)
                RegisterCut(angle.Angle, tube, cuts, seam);
        }

        private void RegisterCut(double sweep, double tube, List<TorusBranchCut> cuts, bool seam, int pole = 0)
        {
            var (sin, cos) = Math.SinCos(tube + _phase);
            var radial = RadialStation(Math.IEEERemainder(sweep - CenterAngle, Math.Tau));
            var side = Math.FusedMultiplyAdd(radial, sin, Level * cos);
            var rounding = AngularRoundoff * double.Hypot(radial, Level);
            cuts.Add(new(new(sweep, seam), Math.Abs(side) <= rounding ? 0 : Math.Sign(side), pole));
        }

        private void TraceBranch(int branch)
        {
            var boundaries = CutsForBranch(_boundaries, branch);
            var knots = SortCircleCuts(CutsForBranch(_knots, branch));
            var sections = ClipCircle(UnitSectionCircle, boundaries, unit =>
            {
                var sweep = CircleAngle(UnitSectionCircle, unit);
                return sweep <= _sweep + AngularRoundoff && TryRead(sweep, branch, out var sample) &&
                    !sample.Collapsed && NormalizeSectionAngle(sample.Tube) <= _tube + AngularRoundoff && _sphere.Contains(sample.Point);
            });
            foreach (var arc in sections.Arcs)
                FitArc(arc, knots, branch);
            foreach (var point in sections.Points)
            {
                var sweep = CircleAngle(UnitSectionCircle, point);
                if (TryRead(sweep, branch, out var sample))
                    AddPoint(sweep, NormalizeSectionAngle(sample.Tube));
            }
        }

        private List<CircleCut> CutsForBranch(List<TorusBranchCut> source, int branch)
        {
            var cuts = source.Where(cut => cut.Branch == 0 || cut.Branch == branch).Select(cut => cut.Cut).ToList();
            SnapRadialCuts(cuts, _sweep);
            for (var i = 0; i < cuts.Count; i++)
            {
                foreach (var turn in _turns)
                    if (Math.Abs(turn - cuts[i].Angle) <= AngularRoundoff)
                    {
                        cuts[i] = cuts[i] with { Angle = turn };
                        break;
                    }
            }
            return cuts;
        }

        private bool TryRead(double sweep, int branch, out TubeSample sample, double? heading = null, bool? turn = null)
        {
            sample = default;
            var centered = heading ?? Math.IEEERemainder(sweep - CenterAngle, Math.Tau);
            var radial = RadialStation(centered);
            if (!TryTube(radial, branch, turn ?? IsTurn(sweep), out var tube, out var collapsed))
                return false;
            var (sin, cos) = Math.SinCos(sweep);
            var (s, c) = Math.SinCos(tube + _phase);
            var radius = collapsed ? 0 : Math.FusedMultiplyAdd(_minor, c, _major);
            var point = _frame.ToWorld(new Point3d(radius * cos, radius * sin, _minor * s));
            var projectedSlope = -(_offset / _scale) * Math.Sin(centered);
            var denominator = Math.FusedMultiplyAdd(radial, s, Level * c);
            var slope = -(projectedSlope * (Big + Small * c)) / denominator;
            var tangent = _frame.ToWorld(new Vector3d(
                -radius * sin - _scale * s * slope * cos, radius * cos - _scale * s * slope * sin, _scale * c * slope));
            sample = new(tube, point, tangent, collapsed);
            return point.IsFinite;
        }

        private bool TryTube(double radial, int branch, bool turn, out double tube, out bool collapsed)
        {
            var coaxial = _offset <= _roundoff;
            var normal = double.Hypot(radial, Level);
            tube = default;
            collapsed = false;
            if (!(normal > 0))
                return false;
            if (coaxial)
            {
                if (!TryCoaxialTube(normal, branch, out tube))
                    return false;
            }
            else
            {
                var amplitude = 2 * Small * normal;
                var difference = MeridianDifference;
                var right = Math.FusedMultiplyAdd(-2 * Big, radial, -difference);
                var absolute = Math.Abs(right);
                if (!turn && absolute - amplitude > AngularRoundoff * (absolute + amplitude + Math.Abs(difference)))
                    return false;
                var reach = !turn && absolute < amplitude ? CircularLineIntersection.HalfChordLength(amplitude, absolute) : 0;
                tube = Math.Atan2(-Level, radial) + branch * Math.Atan2(reach, right) - _phase;
            }
            foreach (var pole in _sharedPoles)
            {
                var (s, c) = Math.SinCos(pole + _phase);
                var side = Math.FusedMultiplyAdd(radial, s, Level * c);
                if (branch * side > AngularRoundoff * normal || turn && Math.Abs(side) <= AngularRoundoff * normal)
                {
                    tube = pole;
                    collapsed = true;
                    break;
                }
            }
            return true;
        }

        private bool IsTurn(double sweep) => _turns.Contains(sweep == Math.Tau ? 0 : sweep);

        private bool TryCoaxialTube(double normal, int branch, out double tube)
        {
            var radius = _sphereRadius / _scale;
            var inner = Math.Abs(normal - Small);
            var outer = normal + Small;
            var low = radius - inner;
            var high = outer - radius;
            var centers = double.Hypot(_major, _center.Z);
            if (double.IsFinite(centers + _minor))
            {
                low = (_sphereRadius - Math.Abs(centers - _minor)) / _scale;
                high = ((centers + _minor) - _sphereRadius) / _scale;
            }
            var roundoff = AngularRoundoff * (outer + radius);
            tube = default;
            if (low < -roundoff || high < -roundoff)
                return false;
            // Compute the small half-angle near tangency from the original
            // distance difference, which can survive rounding of the cosine.
            var opening = 2 * Math.Atan2(Math.Sqrt(Math.Max(0, low) * (radius + inner)),
                Math.Sqrt(Math.Max(0, high) * (outer + radius)));
            tube = Math.Atan2(Level, -Big) - branch * opening - _phase;
            return true;
        }

        private double CenterAngle => Math.Atan2(_center.Y, _center.X);
        private double MinimumStation => (_major - _offset) / _scale;
        private double MaximumStation => Big + _offset / _scale;

        private void AddStationCuts(List<CircleCut> cuts, double station, bool splitsChart)
        {
            var a = station - MinimumStation;
            var b = MaximumStation - station;
            var roundoff = AngularRoundoff * (Math.Abs(station) + MaximumStation);
            if (!double.IsFinite(station) || a < -roundoff || b < -roundoff)
                return;
            var angle = 2 * Math.Atan2(Math.Sqrt(Math.Max(0, a)), Math.Sqrt(Math.Max(0, b)));
            var center = CenterAngle;
            cuts.Add(new(NormalizeSectionAngle(center - angle), splitsChart));
            cuts.Add(new(NormalizeSectionAngle(center + angle), splitsChart));
        }

        private double RadialStation(double heading)
        {
            var sine = Math.Sin(heading / 2);
            return Math.FusedMultiplyAdd(2 * (_offset / _scale), sine * sine, MinimumStation);
        }
    }
}
