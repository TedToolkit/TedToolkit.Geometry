namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    internal static (SurfaceParameterAxis Axis, double Start, double End)? ReadAxialRuling(BSplineSurface support,
        Bounds2d domain, Point3d origin, Vector3d axis, double roundoff) =>
        SplinePairSection.ReadAxialRuling(support, domain, origin, axis, roundoff);

    private sealed partial class SplinePairSection
    {
        internal static (SurfaceParameterAxis Axis, double Start, double End)? ReadAxialRuling(BSplineSurface support,
            Bounds2d domain, Point3d origin, Vector3d axis, double roundoff)
        {
            foreach (var chart in ReadRulings(support, domain, roundoff))
            {
                if (chart.Ruling.Cross(axis).Length > roundoff)
                    continue;
                var anchor = chart.Profile.ControlPoints[0];
                var flat = true;
                foreach (var point in chart.Profile.ControlPoints)
                    flat &= Math.Abs(point.OffsetFrom(anchor).Dot(axis)) <= roundoff;
                if (!flat)
                    continue;
                var start = anchor.OffsetFrom(origin).Dot(axis);
                return (chart.Map.Swap ? SurfaceParameterAxis.U : SurfaceParameterAxis.V, start, start + chart.Ruling.Dot(axis));
            }
            return null;
        }

        private bool TryIntersectRuled()
        {
            var scale = Math.Max(1, Math.Max(first.GetControlNetBounds().Size.Length, second.GetControlNetBounds().Size.Length));
            var roundoff = Math.Min(tolerance / 256, AngularRoundoff * scale);
            var candidatesA = ReadRulings(first, firstDomain, roundoff).ToArray();
            if (candidatesA.Length == 0)
                return false;
            var candidatesB = ReadRulings(second, secondDomain, roundoff).ToArray();
            foreach (var a in candidatesA)
            foreach (var b in candidatesB)
            {
                var axisA = a.Ruling.Divide(a.Ruling.Length);
                var axisB = b.Ruling.Divide(b.Ruling.Length);
                var cross = axisA.Cross(axisB);
                try
                {
                    if (cross.Length <= AngularRoundoff)
                    {
                        if (axisA.Cross(b.Ruling).Length <= roundoff && TryIntersectParallelRuled(a, b, axisA, roundoff))
                            return true;
                    }
                    else if (roundoff / cross.Length <= tolerance / 32 && cross.TryNormalizeDirection(out var normal))
                    {
                        // Equality of the two profile heights eliminates both axial
                        // parameters. The dual basis then recovers their coordinates.
                        var frame = new RulingProjection(_origin, normal.Divide(scale),
                            axisB.Cross(normal).Divide(a.Ruling.Length * cross.Length),
                            normal.Cross(axisA).Divide(b.Ruling.Length * cross.Length));
                        var (regularClock, alignedClock, cylinderClock) = (false, false, false);
                        if (Math.Abs(axisA.Dot(axisB)) <= AngularRoundoff &&
                            first.RecognizeAnalyticSupport(0) is CylinderSurface3d cylinderA)
                        {
                            if (second.RecognizeAnalyticSupport(0) is CylinderSurface3d cylinderB &&
                                Math.Abs(cylinderA.Radius - cylinderB.Radius) <= roundoff)
                            {
                                regularClock = true;
                                alignedClock = HasAlignedRuledAxisCenters(cylinderA, cylinderB, frame, roundoff / scale);
                            }
                            // A joined sheet supplies a proved rectangular polynomial extrusion
                            // as the second operand. Retain the cylinder's angular clock.
                            cylinderClock = preferRegularRuledSections && a.Profile.Degree == 2 && b.Profile.Degree == 3 &&
                                b.Profile.Weights.IsEmpty;
                        }
                        if (TryIntersectCrossRuled(a, b, frame, roundoff, scale, regularClock, alignedClock, cylinderClock))
                            return true;
                    }
                }
                catch (ArithmeticException)
                {
                    // A rejected projection has no output. Retry with another
                    // ruling or let the general patch search handle the pair.
                    ResetSectionOutput();
                }
            }
            return false;
        }

        private bool TryIntersectCrossRuled(RuledChart a, RuledChart b, RulingProjection frame, double roundoff, double scale,
            bool regularClock, bool alignedClock, bool cylinderClock)
        {
            var heightsA = ReadMonotoneProfiles(a.Profile, frame, roundoff / scale);
            var heightsB = ReadMonotoneProfiles(b.Profile, frame, roundoff / scale);
            if (heightsA is null || heightsB is null)
                return false;
            var contacts = new List<SectionUvPair>();
            foreach (var spanA in heightsA)
            foreach (var spanB in heightsB)
                TraceRuledProfiles(a, spanA, b, spanB, frame, roundoff / scale, _segments, contacts, regularClock, alignedClock,
                    cylinderClock);

            ReadRuledJunctions(_segments, roundoff);
            AssembleDistinctSections(point => _junctions.Any(junction => junction.Point.OffsetFrom(point).Length <= tolerance / 64));
            foreach (var contact in contacts)
                if (!_segments.Any(segment => SameSite(segment.Start, contact) || SameSite(segment.End, contact)))
                {
                    var point = first.Evaluate(contact.First.X, contact.First.Y);
                    if (_junctions.All(junction => junction.Point.OffsetFrom(point).Length > tolerance / 64))
                        AddContact(contact);
                }
            return true;
        }

        private static IEnumerable<RuledChart> ReadRulings(BSplineSurface surface, Bounds2d domain, double roundoff)
        {
            var active = surface.Extract(domain).Reparameterize(UnitSquare);
            if (TryReadRuling(active, new(domain, false, false, false), roundoff, out var alongV))
                yield return alongV;
            if (TryReadRuling(active.SwapUV(), new(domain, true, false, false), roundoff, out var alongU))
                yield return alongU;
        }

        private static bool TryReadRuling(BSplineSurface surface, SplineChartMap map, double roundoff, out RuledChart chart)
        {
            chart = default;
            if (HasDiscontinuity(surface.KnotsU, surface.DegreeU) || HasDiscontinuity(surface.KnotsV, surface.DegreeV))
                return false;
            var stride = surface.ControlPointCountV;
            var points = surface.ControlPoints;
            var weights = surface.Weights;
            var ruling = points[stride - 1].OffsetFrom(points[0]);
            if (!(ruling.Length > roundoff && double.IsFinite(ruling.Length)))
                return false;
            for (var j = 1; j < stride; j++)
            {
                var target = ruling.Scale(Greville(surface.KnotsV, j, surface.DegreeV));
                for (var i = 0; i < points.Length; i += stride)
                    if ((!weights.IsEmpty && weights[i] != weights[i + j]) ||
                        points[i + j].OffsetFrom(points[i]).Subtract(target).Length > roundoff)
                        return false;
            }
            chart = new(surface.CreateIsoCurveAtV(0), ruling, map, surface.KnotsV.ToArray().Distinct().ToArray());
            return true;
        }

        private static MonotoneProfile[]? ReadMonotoneProfiles(BSplineCurve profile, RulingProjection frame, double roundoff)
        {
            var result = new List<MonotoneProfile>();
            foreach (var interval in SplitAtKnots(profile.Knots, new(profile.DomainStart, profile.DomainEnd)))
            {
                var patch = profile.Extract(interval);
                var sites = BSplineCurve.CoordinateStationaryParameters(patch, frame.Height);
                var start = interval.Min;
                foreach (var fraction in sites.Skip(1))
                {
                    var end = fraction == 1 ? interval.Max : interval.Evaluate(fraction);
                    var resolution = 4 * AngularRoundoff * interval.Length;
                    if (end <= start || fraction < 1 && Math.Min(end - start, interval.Max - end) <= resolution)
                        continue;
                    var piece = patch.Extract(new(start, end));
                    var controls = piece.ControlPoints;
                    var min = frame.ReadHeight(controls[0]);
                    var max = frame.ReadHeight(controls[^1]);
                    if (Math.Abs(max - min) <= roundoff)
                        return null;
                    var order = Math.Sign(max - min);
                    var previous = min;
                    foreach (var point in controls[1..])
                    {
                        var value = frame.ReadHeight(point);
                        if (order * (value - previous) < -roundoff)
                            return null;
                        previous = value;
                    }
                    result.Add(new(piece, min, max));
                    start = end;
                }
            }
            return result.ToArray();
        }

        private void TraceRuledProfiles(RuledChart a, MonotoneProfile spanA, RuledChart b, MonotoneProfile spanB,
            RulingProjection frame, double roundoff, List<SplineSectionDraft> segments, List<SectionUvPair> contacts,
            bool regularClock, bool alignedClock, bool cylinderClock)
        {
            if (!spanA.Heights.TryIntersect(spanB.Heights, out var height))
            {
                var separation = Math.Max(spanA.Heights.Min, spanB.Heights.Min) - Math.Min(spanA.Heights.Max, spanB.Heights.Max);
                if (separation <= roundoff)
                {
                    var at = Math.Min(spanA.Heights.Max, spanB.Heights.Max) + separation / 2;
                    var contact = Read(at, endpoint: true);
                    if (Inside(contact.Axial))
                        contacts.Add(contact.Site);
                }
                return;
            }

            var cuts = new SortedSet<double> { height.Min, height.Max };
            if (height.Length > 0)
            {
                ReadCuts(frame.FirstDual, a.AxialKnots, sign: 1);
                ReadCuts(frame.SecondDual, b.AxialKnots, sign: -1);
            }
            var sites = cuts.ToArray();
            var firstHeight = ReadProfileHeightShape(spanA, a.Ruling, frame, roundoff);
            var secondHeight = ReadProfileHeightShape(spanB, b.Ruling, frame, roundoff);
            var affineHeight = firstHeight == RuledProfileHeightShape.Regular && secondHeight == RuledProfileHeightShape.Regular &&
                (height != spanA.Heights || height != spanB.Heights) && KeepsClippedProfileEnds();
            for (var i = 0; i < sites.Length; i++)
            {
                var at = sites[i];
                var site = Read(at, endpoint: true);
                if (Inside(site.Axial))
                    contacts.Add(site.Site);
                if (i == sites.Length - 1)
                    continue;
                var range = new ParameterInterval(at, sites[i + 1]);
                var middle = Read(range.Midpoint);
                if (!Inside(middle.Axial))
                    continue;
                var end = Read(range.Max, endpoint: true);
                if (!Inside(site.Axial) || !Inside(end.Axial))
                    throw new ArithmeticException("A projected ruling cut is outside its axial window.");
                var firstClock = secondHeight == RuledProfileHeightShape.Regular
                    ? ReadProfileClock(spanA, firstHeight, spanB, range) : null;
                var secondClock = firstHeight == RuledProfileHeightShape.Regular
                    ? ReadProfileClock(spanB, secondHeight, spanA, range) : null;
                var regularClips = firstClock is null && secondClock is null && !affineHeight &&
                    range == height && range != spanA.Heights && range != spanB.Heights &&
                    ProvesRegularRetainedProfile(spanA, range) && ProvesRegularRetainedProfile(spanB, range);
                RegularRuledClock? clock = null;
                if (alignedClock)
                {
                    try
                    {
                        clock = ReadAlignedRuledClock(a, spanA, b, spanB, frame, range, roundoff, ReadAlignedSite);
                    }
                    catch (ArithmeticException)
                    {
                        // The existing profile clock remains available when the aligned correspondence cannot be bounded.
                    }
                }
                if (clock is null && cylinderClock && secondHeight == RuledProfileHeightShape.Regular)
                    clock = ReadCylindricalClock(range);
                if (clock is null && (regularClock || cylinderClock))
                    clock = ReadRegularClock(range, firstHeight, secondHeight);
                segments.Add(new(site.Site, middle.Site, end.Site, EvaluateFirst(site.Site), EvaluateFirst(end.Site),
                    range, ReadStation, RegularClock: clock));

                SectionUvPair ReadStation(double fraction)
                {
                    if (fraction == 0)
                        return site.Site;
                    if (fraction == 1)
                        return end.Site;

                    // The native profile parameter crosses its flat projected height with nonzero
                    // spatial speed. Inverting only the regular profile keeps that speed at both ends.
                    if (firstClock is { } firstStations)
                    {
                        var u = double.Lerp(firstStations.Start, firstStations.End, fraction);
                        var level = frame.ReadHeight(spanA.Curve.Evaluate(u));
                        return ReadAt(u, spanB.Invert(level, frame, 0)).Site;
                    }
                    if (secondClock is { } secondStations)
                    {
                        var s = double.Lerp(secondStations.Start, secondStations.End, fraction);
                        var level = frame.ReadHeight(spanB.Curve.Evaluate(s));
                        return ReadAt(spanA.Invert(level, frame, 0), s).Site;
                    }

                    // A regular clipped height needs no easing. Flattening its clock at both
                    // ends can make the cubic fit leave and re-enter the end trim.
                    if ((affineHeight && range == height) || regularClips)
                        return Read(range.Evaluate(fraction)).Site;

                    var eased = Math.Sin(Math.PI / 2 * fraction);
                    return Read(range.Evaluate(eased * eased)).Site;
                }
            }

            RegularRuledClock? ReadCylindricalClock(ParameterInterval range)
            {
                foreach (var weight in spanA.Curve.Weights)
                    if (!(weight > 0 && double.IsFinite(weight)))
                        return null;
                if (spanA.Curve.Weights.IsEmpty || spanA.Curve.FindFirstLowSpeed() is not null)
                    return null;

                var cutterHeights = spanB.Heights;
                var heightScale = Math.Max(1, Math.Max(spanA.Heights.MaximumMagnitude, cutterHeights.MaximumMagnitude));
                var endpointRoundoff = Math.Min(roundoff, CertifiedGeometry.Gamma(8) * heightScale);
                var u0 = ReadCylinderEnd(range.Min);
                var u1 = ReadCylinderEnd(range.Max);
                var step = u1 - u0;
                if (!(Math.Abs(step) > AngularRoundoff))
                    return null;
                return new(Math.Abs(step), ReadClock, ReadRates);

                double ReadCylinderEnd(double height)
                {
                    // A cylinder extremum is a regular angular station. Preserve it when its
                    // height still belongs to the cutter, including a rounded common endpoint.
                    var snapped = spanA.Invert(height, frame, roundoff);
                    return InCutterHeight(frame.ReadHeight(spanA.Curve.Evaluate(snapped))) ? snapped :
                        spanA.Invert(height, frame, 0);
                }

                bool InCutterHeight(double height) =>
                    Math.Abs(height - cutterHeights.Clamp(height)) <= endpointRoundoff;

                (double Cylinder, double Cutter, double Height) ReadPair(double fraction)
                {
                    var u = double.Lerp(u0, u1, fraction);
                    var level = frame.ReadHeight(spanA.Curve.Evaluate(u));
                    return (u, spanB.Invert(level, frame, 0), level);
                }

                SectionUvPair ReadClock(double fraction)
                {
                    var (u, s, _) = ReadPair(fraction);
                    return ReadAt(u, s).Site;
                }

                (Vector2d First, Vector2d Second) ReadRates(double fraction)
                {
                    var (u, s, level) = ReadPair(fraction);
                    var pa = Tangent(spanA.Curve, u).Scale(step);
                    var pb = Tangent(spanB.Curve, s);
                    var rateB = pb.Dot(frame.Height);
                    // Only the cutter's height is inverted. Unlike an eased height
                    // clock, this one keeps the angular tangent even at a circle extremum.
                    if (!(Math.Abs(rateB) > roundoff && double.IsFinite(rateB)))
                        throw new ArithmeticException("The cutter profile does not have a regular height inverse.");
                    // A shared end uses the interior one-sided rate. Only a resolved clamp is constant.
                    var ds = InCutterHeight(level) ? pa.Dot(frame.Height) / rateB : 0;
                    var offset = pb.Scale(ds).Subtract(pa);
                    return (MapRate(a.Map, step, offset.Dot(frame.FirstDual)),
                        MapRate(b.Map, ds, -offset.Dot(frame.SecondDual)));
                }
            }

            RegularRuledClock? ReadRegularClock(ParameterInterval range, RuledProfileHeightShape shapeA,
                RuledProfileHeightShape shapeB)
            {
                if (!ProvesRate(spanA, shapeA) || !ProvesRate(spanB, shapeB) ||
                    !KeepsEndpoint(spanA, range.Min) || !KeepsEndpoint(spanA, range.Max) ||
                    !KeepsEndpoint(spanB, range.Min) || !KeepsEndpoint(spanB, range.Max) ||
                    FlatAt(spanA, shapeA, range.Min) && FlatAt(spanB, shapeB, range.Min) ||
                    FlatAt(spanA, shapeA, range.Max) && FlatAt(spanB, shapeB, range.Max))
                    return null;

                var u0 = spanA.Invert(range.Min, frame, 0);
                var u1 = spanA.Invert(range.Max, frame, 0);
                var s0 = spanB.Invert(range.Min, frame, 0);
                var s1 = spanB.Invert(range.Max, frame, 0);
                var extentA = Math.Abs(u1 - u0);
                var extentB = Math.Abs(s1 - s0);
                var extent = extentA + extentB;
                if (!(extentA > AngularRoundoff && extentB > AngularRoundoff))
                    return null;
                var signA = Math.Sign(u1 - u0);
                var signB = Math.Sign(s1 - s0);
                return new(extent, ReadClock, ReadRates);

                bool ProvesRate(MonotoneProfile profile, RuledProfileHeightShape shape)
                {
                    foreach (var weight in profile.Curve.Weights)
                        if (!(weight > 0 && double.IsFinite(weight)))
                            return false;
                    return shape != RuledProfileHeightShape.Unproved || ProvesRegularRetainedProfile(profile, range);
                }

                static bool FlatAt(MonotoneProfile profile, RuledProfileHeightShape shape, double level) =>
                    shape == RuledProfileHeightShape.FlatAtStart && level == profile.Start ||
                    shape == RuledProfileHeightShape.FlatAtEnd && level == profile.End;

                // The sum of the two forward profile travels is a regular clock even when
                // one height rate vanishes. At a fixed total travel the height difference
                // increases as the first profile takes a greater share of that travel.
                (double U, double S) ReadPair(double fraction)
                {
                    if (fraction == 0)
                        return (u0, s0);
                    if (fraction == 1)
                        return (u1, s1);
                    var total = fraction * extent;
                    var lo = Math.Max(0, total - extentB);
                    var hi = Math.Min(total, extentA);
                    for (var i = 0; i < 56; i++)
                    {
                        var middle = lo + (hi - lo) / 2;
                        if (!(middle > lo && middle < hi))
                            break;
                        var (u, s) = AtTravel(middle);
                        var gap = spanA.Curve.Evaluate(u).OffsetFrom(spanB.Curve.Evaluate(s)).Dot(frame.Height);
                        if (gap > 0)
                            hi = middle;
                        else if (gap < 0)
                            lo = middle;
                        else
                            return (u, s);
                    }
                    return AtTravel(lo + (hi - lo) / 2);

                    (double U, double S) AtTravel(double amount) =>
                        (new ParameterInterval(u0, u1).Clamp(Math.FusedMultiplyAdd(signA, amount, u0)),
                            new ParameterInterval(s0, s1).Clamp(Math.FusedMultiplyAdd(signB, total - amount, s0)));
                }

                SectionUvPair ReadClock(double fraction)
                {
                    var (u, s) = ReadPair(fraction);
                    return ReadAt(u, s).Site;
                }

                (Vector2d First, Vector2d Second) ReadRates(double fraction)
                {
                    var (u, s) = ReadPair(fraction);
                    var pa = Tangent(spanA.Curve, u).Scale(signA);
                    var pb = Tangent(spanB.Curve, s).Scale(signB);
                    var ha = Math.Max(0, pa.Dot(frame.Height));
                    var hb = Math.Max(0, pb.Dot(frame.Height));
                    var total = ha + hb;
                    if (!(total > 0 && double.IsFinite(total)))
                        throw new ArithmeticException("The ruled section has no regular profile clock.");
                    var ua = extent * (hb / total);
                    var sb = extent * (ha / total);
                    var offset = pb.Scale(sb).Subtract(pa.Scale(ua));
                    return (MapRate(a.Map, signA * ua, offset.Dot(frame.FirstDual)),
                        MapRate(b.Map, signB * sb, -offset.Dot(frame.SecondDual)));
                }
            }

            static Vector3d Tangent(BSplineCurve curve, double t) =>
                curve.EvaluateWithDerivative(t, t == curve.DomainEnd ? SplineKnotSide.Left : SplineKnotSide.Right).Derivative;

            static Vector2d MapRate(SplineChartMap map, double profile, double axial) => map.Swap
                ? new(axial * map.Domain.Width, profile * map.Domain.Height)
                : new(profile * map.Domain.Width, axial * map.Domain.Height);

            Point3d EvaluateFirst(SectionUvPair site) => first.Evaluate(site.First.X, site.First.Y);

            SectionUvPair ReadAlignedSite(double u, double s) => ReadAt(u, s).Site;

            (SectionUvPair Site, Point2d Axial) Read(double level, bool endpoint = false)
            {
                // Two extrema at the same model height can differ by a few
                // ulps. Inverting those ulps at a stationary end would move
                // its UV by their square root and hide parallel normals.
                var snap = endpoint ? roundoff : 0;
                return ReadAt(spanA.Invert(level, frame, snap), spanB.Invert(level, frame, snap));
            }

            (SectionUvPair Site, Point2d Axial) ReadAt(double u, double s)
            {
                var offset = spanB.Curve.Evaluate(s).OffsetFrom(spanA.Curve.Evaluate(u));
                var v = offset.Dot(frame.FirstDual);
                var t = -offset.Dot(frame.SecondDual);
                return (new(a.Map.ToInput(new Point2d(u, Math.Clamp(v, 0, 1))),
                    b.Map.ToInput(new Point2d(s, Math.Clamp(t, 0, 1)))), new(v, t));
            }

            bool KeepsClippedProfileEnds()
            {
                var (firstLow, firstHigh) = OrderedProfileEnds(spanA);
                var (secondLow, secondHigh) = OrderedProfileEnds(spanB);
                var direction = new RoundedVector3d(frame.Height);
                return ProvesHeightOrder(spanA.Heights.Min, spanB.Heights.Min, RuledProfileStep(firstLow, secondLow).Dot(direction)) &&
                    ProvesHeightOrder(spanA.Heights.Max, spanB.Heights.Max, RuledProfileStep(firstHigh, secondHigh).Dot(direction)) &&
                    KeepsEndpoint(spanA, height.Min) && KeepsEndpoint(spanA, height.Max) &&
                    KeepsEndpoint(spanB, height.Min) && KeepsEndpoint(spanB, height.Max);

                // A rounded equality only certifies a shared end if the exact represented
                // projection agrees. Require separate extrema to clear the snap allowance.
                bool ProvesHeightOrder(double firstLevel, double secondLevel, RoundedInterval difference) =>
                    firstLevel == secondLevel ? difference == default :
                    firstLevel < secondLevel ? difference.Low > roundoff : difference.High < -roundoff;
            }

            (double Start, double End)? ReadProfileClock(MonotoneProfile owner, RuledProfileHeightShape shape,
                MonotoneProfile companion, ParameterInterval range)
            {
                // An endpoint snap can hide a clip of the flat profile. A tiny height difference
                // there can correspond to a much larger parameter difference in its native clock.
                if (shape is not (RuledProfileHeightShape.FlatAtStart or RuledProfileHeightShape.FlatAtEnd) ||
                    range != owner.Heights)
                    return null;

                var (ownerLow, ownerHigh) = OrderedProfileEnds(owner);
                var (companionLow, companionHigh) = OrderedProfileEnds(companion);
                var direction = new RoundedVector3d(frame.Height);
                if (!MatchesOrInside(RuledProfileStep(companionLow, ownerLow).Dot(direction)) ||
                    !MatchesOrInside(RuledProfileStep(ownerHigh, companionHigh).Dot(direction)) ||
                    !KeepsEndpoint(companion, range.Min) || !KeepsEndpoint(companion, range.Max))
                    return null;

                return owner.Start < owner.End ? (owner.Curve.DomainStart, owner.Curve.DomainEnd) :
                    (owner.Curve.DomainEnd, owner.Curve.DomainStart);

                bool MatchesOrInside(RoundedInterval clearance) => clearance == default || clearance.Low > roundoff;
            }

            bool KeepsEndpoint(MonotoneProfile profile, double level) =>
                profile.Invert(level, frame, roundoff) == profile.Invert(level, frame, 0);

            bool ProvesRegularRetainedProfile(MonotoneProfile profile, ParameterInterval levels)
            {
                var from = profile.Invert(levels.Min, frame, 0);
                var to = profile.Invert(levels.Max, frame, 0);
                if (from == to || !KeepsEndpoint(profile, levels.Min) || !KeepsEndpoint(profile, levels.Max))
                    return false;

                // Binary inversion is ordered in its target level. Check the whole retained parameter
                // interval. A stationary end on the uncut profile does not affect this clip.
                var active = new ParameterInterval(from, to);
                if (CurveTaylorSpan.Read(profile.Curve, active, frame.Origin, continuity: 0) is not [var span] ||
                    !span.TryReadFirstJet(active.Min, active.Max, out _, out var derivative))
                    return false;
                var rate = new RoundedVector3d(derivative.X, derivative.Y, derivative.Z).Dot(new(frame.Height));
                return rate.IsFinite && (from < to ? rate.Low > 0 : rate.High < 0);
            }

            static (Point3d Low, Point3d High) OrderedProfileEnds(MonotoneProfile profile)
            {
                var control = profile.Curve.ControlPoints;
                return profile.Start < profile.End ? (control[0], control[^1]) : (control[^1], control[0]);
            }

            bool Inside(Point2d axial) => UnitSquare.Contains(axial, 8 * roundoff *
                Math.Max(frame.FirstDual.Length, frame.SecondDual.Length) / frame.Height.Length);

            void ReadCuts(Vector3d axial, double[] knots, int sign)
            {
                var projectedB = frame.Project(spanB.Curve, axial, 0);
                foreach (var knot in knots)
                {
                    var projectedA = frame.Project(spanA.Curve, axial, sign * knot);
                    var found = projectedA.IntersectCurve(projectedB, roundoff);
                    foreach (var hit in found.Points)
                        AddCut(hit.FirstPoint.X);
                    foreach (var overlap in found.LinearOverlaps.Concat(found.CurvedOverlaps))
                    {
                        AddCut(projectedA.Evaluate(overlap.FirstParameters.Min).X);
                        AddCut(projectedA.Evaluate(overlap.FirstParameters.Max).X);
                    }
                }
            }

            void AddCut(double value)
            {
                if (value > height.Min + roundoff && value < height.Max - roundoff &&
                    cuts.GetViewBetween(value - roundoff, value + roundoff).Count == 0)
                    cuts.Add(value);
            }
        }

        private enum RuledProfileHeightShape { Unproved, Regular, FlatAtStart, FlatAtEnd }

        private static RuledProfileHeightShape ReadProfileHeightShape(MonotoneProfile span, Vector3d ruling,
            RulingProjection frame, double roundoff)
        {
            var controls = span.Curve.ControlPoints;
            if (controls.Length != span.Curve.Degree + 1 || !span.Curve.IsClamped)
                return RuledProfileHeightShape.Unproved;

            var sign = (RoundedInterval)Math.Sign(span.End - span.Start);
            var direction = new RoundedVector3d(frame.Height);
            var axial = new RoundedVector3d(ruling);
            var shape = RuledProfileHeightShape.Regular;
            for (var i = 1; i < controls.Length; i++)
            {
                var step = RuledProfileStep(controls[i - 1], controls[i]);
                var heightStep = step.Dot(direction).TightMultiply(sign);
                if (heightStep.Low > roundoff)
                    continue;

                // Positive weights preserve this order on a Bézier span. An exact repeated
                // end height is flat only at that end, and its profile velocity must leave the ruling.
                if (heightStep != default || shape != RuledProfileHeightShape.Regular ||
                    (i != 1 && i != controls.Length - 1) || !(step.Cross(axial).ScaledLength().Low > 0))
                    return RuledProfileHeightShape.Unproved;
                shape = i == 1 ? RuledProfileHeightShape.FlatAtStart : RuledProfileHeightShape.FlatAtEnd;
            }
            return shape;
        }

        private static RoundedVector3d RuledProfileStep(Point3d from, Point3d to) => new(
            ((RoundedInterval)to.X).TightSubtract(from.X),
            ((RoundedInterval)to.Y).TightSubtract(from.Y),
            ((RoundedInterval)to.Z).TightSubtract(from.Z));

        private void ReadRuledJunctions(List<SplineSectionDraft> segments, double roundoff)
        {
            var tangentEnds = new List<TangentSectionEnd>();
            foreach (var arc in segments)
            {
                ReadEnd(arc.Start, arc.StartPoint, 1d / 1024, arc.Read);
                ReadEnd(arc.End, arc.EndPoint, 1 - 1d / 1024, arc.Read);
            }
            RegisterJunctions(tangentEnds);

            void ReadEnd(SectionUvPair site, Point3d point, double probe, Func<double, SectionUvPair> read)
            {
                if (IsTangent(site))
                {
                    var near = read(probe);
                    var offset = first.Evaluate(near.First.X, near.First.Y).OffsetFrom(point);
                    if (offset.Length > roundoff && offset.TryNormalizeDirection(out var direction))
                        tangentEnds.Add(new(site, point, direction));
                }
            }
        }

        private readonly record struct RuledChart(BSplineCurve Profile, Vector3d Ruling, SplineChartMap Map, double[] AxialKnots);

        private readonly record struct RegularRuledClock(double Duration, Func<double, SectionUvPair> Read,
            Func<double, (Vector2d First, Vector2d Second)> Rate);

        private readonly record struct MonotoneProfile(BSplineCurve Curve, double Start, double End)
        {
            internal ParameterInterval Heights => new(Math.Min(Start, End), Math.Max(Start, End));

            internal double Invert(double level, RulingProjection frame, double snap)
            {
                var increasing = Start < End;
                if (Math.Min(Math.Abs(level - Start), Math.Abs(level - End)) <= snap)
                    return Math.Abs(level - Start) <= Math.Abs(level - End) ? Curve.DomainStart : Curve.DomainEnd;
                if (increasing ? level <= Start : level >= Start)
                    return Curve.DomainStart;
                if (increasing ? level >= End : level <= End)
                    return Curve.DomainEnd;
                var low = Curve.DomainStart;
                var high = Curve.DomainEnd;
                for (var i = 0; i < 56; i++)
                {
                    var mid = low + (high - low) / 2;
                    if (!(low < mid && mid < high))
                        break;
                    var value = frame.ReadHeight(Curve.Evaluate(mid));
                    if (value == level)
                        return mid;
                    if (increasing == (value < level))
                        low = mid;
                    else
                        high = mid;
                }
                return low + (high - low) / 2;
            }
        }

        private readonly record struct RulingProjection(Point3d Origin, Vector3d Height, Vector3d FirstDual, Vector3d SecondDual)
        {
            internal double ReadHeight(Point3d point) => point.OffsetFrom(Origin).Dot(Height);

            internal BSplineCurve Project(BSplineCurve curve, Vector3d axial, double shift)
            {
                var coordinates = new Point3d[curve.ControlPoints.Length];
                for (var i = 0; i < coordinates.Length; i++)
                {
                    var offset = curve.ControlPoints[i].OffsetFrom(Origin);
                    coordinates[i] = new(offset.Dot(Height), offset.Dot(axial) + shift, 0);
                }
                return new(curve.Degree, coordinates, curve.Knots, curve.Weights);
            }
        }
    }
}
