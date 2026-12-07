namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed partial class TorusRadialSection
    {
        private double EventError => Math.Min(_tolerance / 8, 512 * AngularRoundoff * _scale);

        private void TraceGeneralSections()
        {
            AddDomainCuts();
            if (_parallelCylinder)
                AddParallelCylinderTurns();
            else if (!AddSharedMeridian())
                AddTurnCuts();
            SnapRadialCuts(_cuts, _sweep);
            var cuts = SortCircleCuts(_cuts).Where(cut => cut.Angle < _sweep).ToList();
            cuts.Add(new(_sweep, false));
            _turns.AddRange(cuts.Where(cut => cut.SplitsChart).Select(cut => cut.Angle));
            for (var i = 1; i < cuts.Count; i++)
            {
                var start = cuts[i - 1];
                var end = cuts[i];
                var sweep = new ParameterInterval(start.Angle, end.Angle);
                if (!(sweep.Length > AngularRoundoff))
                    continue;
                var tubes = TubeAngles(sweep.Midpoint);
                for (var branch = 0; branch < tubes.Length; branch++)
                {
                    var tube = tubes[branch];
                    if (tube <= _tube + AngularRoundoff && !AtTorusPole(tube) && InsideRadial(RadialPoint(sweep.Midpoint, tube)))
                        FitTrace(sweep, branch, tubes.Length, tube);
                }
            }
            foreach (var cut in cuts)
            {
                if (SameTorusAngle(_sharedMeridian, cut.Angle))
                    continue;
                foreach (var tube in EndpointAngles(cut.Angle, cut.SplitsChart))
                {
                    if (tube <= _tube + AngularRoundoff && !AtTorusPole(tube) &&
                        SupportGap(RadialPoint(cut.Angle, tube)) <= EventError)
                        AddContact(cut.Angle, tube);
                }
            }
        }

        private double[] TubeAngles(double sweep, bool stationary = false)
        {
            if (_parallelCylinder)
                return stationary ? [] : ParallelTubeAngles(sweep);
            if (double.IsFinite(_sharedMeridian))
                return stationary ? [] : SharedMeridianTubeAngles(sweep);
            var (s, c) = PlanarConic.SinCos(sweep);
            var radial = _toRadial.X.Scale(c).Add(_toRadial.Y.Scale(s));
            var center = _toRadial.Origin.Add(radial.Scale(_major)).AsPoint();
            var x = EncodeDirection(radial).Scale(Minor);
            var y = EncodeDirection(_toRadial.Z).Scale(Minor);
            var angles = new List<CircleCut>();
            foreach (var root in CircleQuadricAngles(EncodePoint(center), x, y, stationary))
                angles.Add(new(NormalizeSectionAngle(root - _phase), false));
            if (!stationary)
                foreach (var pole in _poleTubes)
                    angles.Add(new(pole, false));
            return SortCircleCuts(angles).Select(cut => cut.Angle).ToArray();
        }

        private double[] EndpointAngles(double sweep, bool turn)
        {
            if (_parallelCylinder)
                return ParallelTubeAngles(sweep);
            var angles = TubeAngles(sweep).ToList();
            foreach (var (u, tube) in _stations)
            {
                if (SameTorusAngle(u, sweep) && SupportGap(RadialPoint(sweep, tube)) <= EventError)
                    angles.Add(tube);
            }
            if (turn)
            {
                foreach (var tube in TubeAngles(sweep, stationary: true))
                {
                    if (SupportGap(RadialPoint(sweep, tube)) <= EventError)
                    {
                        // A repeated root can round into two nearby roots.
                        // Keep their shared endpoint at the stationary angle.
                        angles.RemoveAll(candidate => AngularDistance(candidate, tube) <= Math.Min(1e-6, _tolerance / (4 * _minor)));
                        angles.Add(tube);
                    }
                }
            }
            return SortCircleCuts(angles.Select(tube => new CircleCut(tube, false)).ToList()).Select(cut => cut.Angle).ToArray();
        }

        private bool AtTorusPole(double tube) => _poleTubes.Any(pole => SameTorusAngle(pole, tube));

        private bool IsTraceTurn(double sweep) => _turns.Any(turn => SameTorusAngle(turn, sweep));

        private static double AngularDistance(double a, double b) => Math.Abs(Math.IEEERemainder(a - b, Math.Tau));

        private static double Around(double angle, double near) => angle + Math.Round((near - angle) / Math.Tau) * Math.Tau;

        private static double FindNearest(double[] angles, double near) =>
            angles.Length == 0 ? double.NaN : Around(angles.MinBy(angle => AngularDistance(angle, near)), near);
    }
}
