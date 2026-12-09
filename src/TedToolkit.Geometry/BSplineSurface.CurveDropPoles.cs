// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmSurface::FindDegenParamForDirection and the collapsed-boundary
// contact checks of SmSurfaceDropCurve in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private sealed partial class CurveDropTrace
    {
        private readonly List<PoleBoundary> _higherOrderPoles = [];
        private (PoleBoundary Pole, BSplineSurface Surface, bool PowerMap)? _ruledPole;

        private IEnumerable<ParameterInterval> FindPoleContacts(Point3d pole, ParameterInterval range)
        {
            var distanceTolerance = PoleRoundoff(pole);
            ICurve3d? searchable = curve switch
            {
                BSplineCurve or Line3d or LineSegment3d or Circle3d or CircularArc3d or Ellipse3d or
                    EllipticalArc3d or Parabola3d or Hyperbola3d => curve,
                HermiteCurve3d hermite => hermite.ToBSplineCurve(),
                HomogeneousBSplineCurve homogeneous when homogeneous.TryToBSplineCurve(out var spline) => spline,
                _ => null,
            };
            if (searchable is not null)
                foreach (var contact in searchable.SolvePoint(pole, new(CurvePointQuery.Intersect, distanceTolerance), range))
                    yield return contact.Parameters;
            if (curve.Evaluate(range.Min).OffsetFrom(pole).Length <= distanceTolerance)
                yield return new(range.Min);
            if (curve.Evaluate(range.Max, SplineKnotSide.Left).OffsetFrom(pole).Length <= distanceTolerance)
                yield return new(range.Max);
        }

        private static double PoleRoundoff(Point3d pole) => 512 * DropRoundoff * Math.Max(1, pole.MaximumMagnitude);

        private IEnumerable<(ParameterInterval Parameters, double? Representative)> FindOffsetPoleContacts(
            PoleBoundary pole, ParameterInterval range)
        {
            if (pole.LeadingRow is not { } row)
                yield break;
            var normal = ReadCommonPoleNormal(pole.Point, row);
            var distanceTolerance = PoleRoundoff(pole.Point);
            if (normal is { } axis && AsSplineForProjection(range) is { } spline)
            {
                var projection = PlaneProjection3d.Parallel(pole.Point, axis);
                var options = new CurvePointSearchOptions(DistanceTolerance: distanceTolerance, DistanceLimit: 0);
                foreach (var solution in spline.SolveProjectedPoint(pole.Point, projection, options, range))
                    yield return (solution.Parameters, null);
                yield break;
            }

            // The first noncollapsed row defines the family of limiting tangent planes.
            var surrogate = BuildPoleFan(pole.Point, row);
            var free = new ParameterInterval(row.DomainStart, row.DomainEnd);
            var edge = new CurveOnSurface(surrogate, new BSplineCurve(1, [new(1, free.Min, 0), new(1, free.Max, 0)],
                [free.Min, free.Min, free.Max, free.Max]));
            var angular = free;
            if (normal is not null)
            {
                // A single regular representative suffices for a common normal line.
                var selected = double.NaN;
                for (var i = 1; i < 8; i++)
                {
                    var parameter = free.Evaluate(i / 8d);
                    var (_, dr, dw) = surrogate.EvaluateWithDerivatives(1, parameter);
                    if (dr.TryNormalizeDirection(out var u) && dw.TryNormalizeDirection(out var v) &&
                        u.Cross(v).Length > SurfaceNormalLimit)
                    {
                        selected = parameter;
                        break;
                    }
                }
                if (double.IsNaN(selected))
                    yield break;
                angular = new(selected);
            }
            var hits = edge.SearchSurfaceCrossings(curve, range, angular, distanceTolerance, 4096, out var complete,
                normalOrigin: pole.Point);
            if (!complete)
                yield break;
            foreach (var hit in hits)
                if (hit.Witness.FirstPoint.OffsetFrom(pole.Point).Length > distanceTolerance)
                    yield return (new(hit.Witness.FirstParameter), normal is null ? hit.Witness.SecondParameter : null);
        }

        private BSplineCurve? AsSplineForProjection(ParameterInterval range) => curve switch
        {
            BSplineCurve spline => spline,
            HermiteCurve3d hermite => hermite.ToBSplineCurve(),
            Parabola3d parabola => parabola.WithDomain(range).ToBSplineCurve(),
            HomogeneousBSplineCurve homogeneous when homogeneous.TryToBSplineCurve(out var spline) => spline,
            Line3d or LineSegment3d => new BSplineCurve(1, [curve.Evaluate(range.Min), curve.Evaluate(range.Max)],
                [range.Min, range.Min, range.Max, range.Max]),
            _ => null,
        };

        private bool IsConstantSpatialCurve(ParameterInterval range)
        {
            if (AsSplineForProjection(range) is not { } spline)
                return false;
            var point = spline.Evaluate(range.Min);
            var allowance = PoleRoundoff(point);
            foreach (var control in spline.Extract(range).ControlPoints)
                if (control.OffsetFrom(point).Length > allowance)
                    return false;
            return true;
        }

        private PoleBoundary ReadPoleBoundary(SurfaceBoundarySides side, Point3d point, BSplineSurface patch)
        {
            var fixedU = IsConstantPoleU(side);
            var degree = fixedU ? patch.DegreeU : patch.DegreeV;
            var count = fixedU ? patch.ControlPointCountU : patch.ControlPointCountV;
            var allowance = Math.Min(PoleRoundoff(point), tolerance / 64);
            if (!IsCollapsed(ReadBoundaryRow(patch, side, 0)))
                return new(side, point, 1, null, null);
            for (var order = 1; order <= degree; order++)
            {
                var row = ReadBoundaryRow(patch, side, order);
                if (IsCollapsed(row))
                    continue;
                var singleNoncollapsedRow = order == count - 1;
                var fanEdge = singleNoncollapsedRow ? row :
                    order > 1 && patch.Weights.IsEmpty ? ReadMonotoneFanEdge(side, point, patch, count, order) : null;
                var hull = order > 1 && fanEdge is null ? patch : null;
                var pole = new PoleBoundary(side, point, order, row, fanEdge, hull);
                if (order > 1)
                {
                    _higherOrderPoles.Add(pole);
                    if (fanEdge is not null)
                        _ruledPole ??= (pole, BuildPoleFan(point, fanEdge), singleNoncollapsedRow && patch.Weights.IsEmpty);
                }
                return pole;
            }
            return new(side, point, 1, null, null);

            bool IsCollapsed(BSplineCurve row)
            {
                foreach (var control in row.ControlPoints)
                    if (control.OffsetFrom(point).Length > allowance)
                        return false;
                return true;
            }
        }

        private BSplineCurve? ReadMonotoneFanEdge(SurfaceBoundarySides side, Point3d pole, BSplineSurface patch,
            int count, int firstNoncollapsed)
        {
            var edge = ReadBoundaryRow(patch, side, count - 1);
            var reference = 0;
            var longest = 0d;
            for (var i = 0; i < edge.ControlPoints.Length; i++)
            {
                var length = edge.ControlPoints[i].OffsetFrom(pole).Length;
                if (length > longest)
                    (reference, longest) = (i, length);
            }
            if (!edge.ControlPoints[reference].OffsetFrom(pole).TryNormalizeDirection(out var direction))
                return null;

            var limit = Math.Min(PoleRoundoff(pole), tolerance / 64);
            var previous = 0d;
            for (var i = firstNoncollapsed; i < count - 1; i++)
            {
                var row = ReadBoundaryRow(patch, side, i);
                var fraction = row.ControlPoints[reference].OffsetFrom(pole).Dot(direction) / longest;
                if (!(previous < fraction && fraction < 1))
                    return null;
                for (var j = 0; j < edge.ControlPoints.Length; j++)
                {
                    var expected = edge.ControlPoints[j].OffsetFrom(pole).Scale(fraction);
                    if (row.ControlPoints[j].OffsetFrom(pole).Subtract(expected).Length > limit)
                        return null;
                }
                previous = fraction;
            }
            return edge;
        }

        private static BSplineSurface BuildPoleFan(Point3d pole, BSplineCurve edge)
        {
            var count = edge.ControlPoints.Length;
            var controls = new Point3d[2 * count];
            controls.AsSpan(0, count).Fill(pole);
            edge.ControlPoints.CopyTo(controls.AsSpan(count));
            var weights = edge.Weights.IsEmpty ? [] : new double[2 * count];
            if (weights.Length > 0)
            {
                edge.Weights.CopyTo(weights);
                edge.Weights.CopyTo(weights.AsSpan(count));
            }
            return BSplineSurface.CreateUnclamped(1, edge.Degree, controls, [0, 0, 1, 1], edge.Knots, weights);
        }

        private bool TryProjectRuledPole(Point3d target, Point2d? seed, bool requireLocal, out Point2d uv)
        {
            uv = default;
            if (_ruledPole is not { } ruled)
                return false;

            var (pole, fan, powerMap) = ruled;
            var fixedU = IsConstantPoleU(pole.Side);
            Point2d? hint = null;
            if (seed is { } previous)
            {
                var free = fixedU ? previous.Y : previous.X;
                var ray = pole.FanEdge!.Evaluate(free).OffsetFrom(pole.Point);
                var initialRadius = ray.TryNormalizeDirection(out var radial)
                    ? Math.Clamp(target.OffsetFrom(pole.Point).Dot(radial) / ray.Length, 0, 1) : 0;
                hint = new(initialRadius, free);
            }

            SurfacePointDrop drop = default;
            var local = hint is { } start && fan.TryDropPointFromSeed(target, fan.ActiveSurfaceBounds, start, out drop);
            if (!local && (requireLocal || !fan.TryDropPoint(target, out drop, preferredParameters: hint)))
                return false;
            uv = MapRuledPoleParameters(pole, powerMap, drop.Parameters);
            return true;
        }

        private Point2d[] ReadClosestStartParameters(Point3d target)
        {
            var options = new SurfacePointSearchOptions(DistanceTolerance: Math.Max(tolerance / 100, SurfaceEffectiveZero));
            return _ruledPole is { } ruled
                ? ruled.Surface.SolvePoint(target, options)
                    .Select(solution => MapRuledPoleParameters(ruled.Pole, ruled.PowerMap, solution.Parameters.Min)).ToArray()
                : surface.SolvePoint(target, options, bounds).Select(solution => solution.Parameters.Min).ToArray();
        }

        private Point2d MapRuledPoleParameters(PoleBoundary pole, bool powerMap, Point2d parameters)
        {
            var fixedU = IsConstantPoleU(pole.Side);
            var axis = fixedU ? bounds.U : bounds.V;
            var upper = pole.Side is SurfaceBoundarySides.MaximumU or SurfaceBoundarySides.MaximumV;
            var (radius, along) = (parameters.X, parameters.Y);
            if (powerMap || radius == 0 || radius == 1)
                return At(Math.Pow(radius, 1d / pole.Order));

            // A positive rational blend with one noncollapsed row and a
            // polynomial blend of increasing radial coefficients are monotone.
            var length = pole.FanEdge!.Evaluate(along).OffsetFrom(pole.Point).Length;
            if (!(length > 0))
                return At(0);
            var low = 0d;
            var high = 1d;
            for (var i = 0; i < 54; i++)
            {
                var middle = double.Lerp(low, high, .5);
                var uv = At(middle);
                var fraction = surface.Evaluate(uv.X, uv.Y).OffsetFrom(pole.Point).Length / length;
                if (fraction < radius)
                    low = middle;
                else
                    high = middle;
            }
            return At(double.Lerp(low, high, .5));

            Point2d At(double inward)
            {
                var coordinate = axis.Evaluate(upper ? 1 - inward : inward);
                return fixedU ? new(coordinate, along) : new(along, coordinate);
            }
        }

        private static Vector3d? ReadCommonPoleNormal(Point3d center, BSplineCurve row)
        {
            var longest = default(Vector3d);
            var length = 0d;
            foreach (var point in row.ControlPoints)
            {
                var offset = point.OffsetFrom(center);
                if (offset.Length > length)
                    (longest, length) = (offset, offset.Length);
            }
            if (!longest.TryNormalizeDirection(out var first) || !double.IsFinite(length))
                return null;
            var cross = default(Vector3d);
            foreach (var point in row.ControlPoints)
            {
                var candidate = first.Cross(point.OffsetFrom(center).Divide(length));
                if (candidate.Length > cross.Length)
                    cross = candidate;
            }
            if (cross.Length <= SurfaceNormalLimit || !cross.TryNormalizeDirection(out var normal))
                return null;
            foreach (var point in row.ControlPoints)
                if (Math.Abs(point.OffsetFrom(center).Divide(length).Dot(normal)) > 512 * DropRoundoff)
                    return null;
            return normal;
        }

        private bool IsBeyondPole(ParameterInterval range, List<PoleContact> poles)
        {
            if (!poles.Exists(contact => contact.Boundary.FanEdge is not null || contact.Boundary.ControlHull is not null))
                return false;
            ReadOnlySpan<Point3d> controls = curve switch
            {
                BSplineCurve spline => spline.Extract(range).ControlPoints,
                Line3d or LineSegment3d => new Point3d[] { curve.Evaluate(range.Min), curve.Evaluate(range.Max) },
                _ => [],
            };
            if (controls.IsEmpty)
                return false;
            foreach (var contact in poles)
            {
                var pole = contact.Boundary;
                if (pole.FanEdge is null && pole.ControlHull is null)
                    continue;
                var insideNormalCone = true;
                foreach (var point in controls)
                {
                    var offset = point.OffsetFrom(pole.Point);
                    if (offset.Length <= PoleRoundoff(pole.Point))
                        continue;
                    if (!offset.TryNormalizeDirection(out var direction))
                    {
                        insideNormalCone = false;
                        break;
                    }
                    if (!IsSupportedByPole(pole, direction))
                    {
                        insideNormalCone = false;
                        break;
                    }
                }
                if (insideNormalCone)
                    return true;
            }
            return false;
        }

        private static bool IsSupportedByPole(PoleBoundary pole, Vector3d direction)
        {
            var allowance = PoleRoundoff(pole.Point);
            if (pole.FanEdge is { } edge)
            {
                // A ruled patch lies on the segments from its pole to the opposite edge.
                var plane = new Plane3d(pole.Point.Along(direction, allowance), direction);
                return !edge.ClassifyAgainstPlane(plane).Any(region => region.Side == CurvePlaneSide.Positive);
            }
            // With positive weights, every surface point lies in its control hull.
            foreach (var control in pole.ControlHull!.ControlPoints)
                if (control.OffsetFrom(pole.Point).Dot(direction) > allowance)
                    return false;
            return true;
        }

        private static bool SupportsPole(PoleBoundary pole, Point3d target)
        {
            var offset = target.OffsetFrom(pole.Point);
            return offset.TryNormalizeDirection(out var direction) && IsSupportedByPole(pole, direction);
        }

        private bool TrySeedCurvedPole(PoleBoundary pole, Point3d target, Point2d? seed, out Point2d uv)
        {
            var fixedU = IsConstantPoleU(pole.Side);
            var radial = fixedU ? bounds.U : bounds.V;
            var angular = fixedU ? bounds.V : bounds.U;
            var along = seed is { } previous ? fixedU ? previous.Y : previous.X : angular.Midpoint;
            if (seed is null && target.OffsetFrom(pole.Point).TryNormalizeDirection(out var direction))
            {
                var best = double.NegativeInfinity;
                for (var i = 0; i <= 8; i++)
                {
                    var parameter = angular.Evaluate(i / 8d);
                    var ray = pole.LeadingRow!.Evaluate(parameter).OffsetFrom(pole.Point);
                    if (!ray.TryNormalizeDirection(out var unit))
                        continue;
                    var alignment = direction.Dot(unit);
                    if (alignment > best)
                        (best, along) = (alignment, parameter);
                }
                along = FindPoleDirection(pole, angular, along, direction, default);
            }
            uv = BoundaryCoordinates(pole.Side, along);
            if (SupportsPole(pole, target))
                return true;

            var section = fixedU ? surface.CreateIsoCurveAtV(along, radial) : surface.CreateIsoCurveAtU(along, radial);
            var window = radial;
            if (seed is { } hint)
            {
                var coordinate = fixedU ? hint.X : hint.Y;
                var width = radial.Length / 4;
                window = new(radial.Clamp(coordinate - width), radial.Clamp(coordinate + width));
            }
            var solution = section.DropPoint(target, interval: window).Solution;
            if (solution is not { } point)
                return false;
            var value = point.Parameters.Min;
            uv = fixedU ? new(value, along) : new(along, value);
            return true;
        }

        private SurfaceCurveDrop BuildCollapsedPoleTrace(PoleBoundary pole, ParameterInterval range)
        {
            var reverse = pole.Side is SurfaceBoundarySides.MinimumU or SurfaceBoundarySides.MaximumV;
            var first = ParameterOnPoleSide(bounds, pole.Side, reverse ? 1 : 0);
            var last = ParameterOnPoleSide(bounds, pole.Side, reverse ? 0 : 1);
            var uv = new BSplineCurve(1, [ToPoint(first), ToPoint(last)], [range.Min, range.Min, range.Max, range.Max]);
            var distance = curve.Evaluate(range.Min).OffsetFrom(pole.Point).Length;
            return new(new CurveOnSurface(surface, uv, bounds), distance, 0);
        }

        private Sample ResolvePole(double parameter, SplineKnotSide side, double toward, List<PoleContact> poles,
            Point2d? seed, Point2d? singularDeparture = null)
        {
            var source = curve.EvaluateJet(parameter, side);
            var probeParameter = singularDeparture is null
                ? double.Lerp(parameter, toward, 1d / 64)
                : new ParameterInterval(parameter, toward).Evaluate(SingularStepOffFraction);
            var probe = singularDeparture is { } foot
                ? ReadProjection(probeParameter, curve.EvaluateJet(probeParameter, SplineKnotSide.Right), foot)
                : Project(probeParameter, SplineKnotSide.Right, seed);
            if (singularDeparture is null && (!probe.Accepted || probeParameter == parameter))
                return Project(parameter, side, seed);

            Sample best = default;
            var bestChartDistance = double.PositiveInfinity;
            var target = source.FirstDerivative.Scale(side == SplineKnotSide.Left ? -1 : 1);
            var secant = curve.Evaluate(probeParameter).OffsetFrom(source.Position);
            target.TryNormalizeDirection(out var direction);
            if (secant.TryNormalizeDirection(out var localDirection) && direction.Dot(localDirection) <= 0)
                direction = localDirection;
            foreach (var contact in poles)
            {
                var pole = contact.Boundary;
                var offset = source.Position.OffsetFrom(pole.Point);
                if (offset.Length <= PoleRoundoff(pole.Point))
                    offset = default;
                var fixedU = IsConstantPoleU(pole.Side);
                var free = fixedU ? bounds.V : bounds.U;
                var initial = fixedU ? probe.Uv.Y : probe.Uv.X;
                var aim = direction;
                if (pole.ControlHull is not null && offset == default && target == default)
                {
                    // A source that reaches the pole with zero speed still has
                    // a one-sided direction in its first nonzero derivative.
                    if (source.SecondDerivative.TryNormalizeDirection(out var second))
                        aim = second;
                    else if (source.ThirdDerivative is { } thirdDerivative && thirdDerivative.TryNormalizeDirection(out var third))
                        aim = side == SplineKnotSide.Left ? third.Scale(-1) : third;
                }
                var representative = contact.Representative ?? (singularDeparture is not null
                    ? initial
                    : pole.ControlHull is not null && offset != default
                        ? ReadPoleDepartureLimit(pole, parameter, probe, free)
                        : FindPoleDirection(pole, free, initial, aim, offset));
                var uv = BoundaryCoordinates(pole.Side, representative);
                var deviation = ReadDeviation(source.Position, uv);
                var distance = source.Position.OffsetFrom(surface.Evaluate(uv.X, uv.Y)).Length;
                var chartDistance = fixedU ? Math.Abs(uv.X - probe.Uv.X) / bounds.Width :
                    Math.Abs(uv.Y - probe.Uv.Y) / bounds.Height;
                if (contact.Representative is not null)
                    chartDistance += Math.Abs(representative - initial) / free.Length;
                if (deviation <= Math.Max(PoleRoundoff(source.Position), 512 * DropRoundoff * offset.Length) &&
                    (chartDistance < bestChartDistance || chartDistance == bestChartDistance && distance < best.Distance))
                {
                    var rate = pole.Order > 1 ? probe.Rate :
                        ReadPoleRate(uv, fixedU, source, offset, probe.Rate, contact.Representative is not null);
                    best = new(parameter, uv, rate, distance, deviation, true);
                    bestChartDistance = chartDistance;
                }
            }
            return best.Accepted ? best : Project(parameter, side, seed);
        }

        private double ReadPoleDepartureLimit(PoleBoundary pole, double parameter, Sample probe, ParameterInterval free)
        {
            // The tangent of an offset curve also includes rotation of the surface
            // normal. Continue the free coordinate to zero radial displacement.
            var middle = Project(double.Lerp(parameter, probe.Parameter, .25), SplineKnotSide.Right, probe.Uv,
                requireLocal: true);
            var inner = Project(double.Lerp(parameter, probe.Parameter, .0625), SplineKnotSide.Right,
                middle.Accepted ? middle.Uv : probe.Uv, requireLocal: true);
            var fixedU = IsConstantPoleU(pole.Side);
            var outerPoint = Read(probe.Uv);
            if (!middle.Accepted || !inner.Accepted)
                return outerPoint.Free;
            var middlePoint = Read(middle.Uv);
            var innerPoint = Read(inner.Uv);
            if (!(0 < innerPoint.Radius && innerPoint.Radius < middlePoint.Radius && middlePoint.Radius < outerPoint.Radius))
                return innerPoint.Free;
            var outerLimit = AtZero(outerPoint, middlePoint);
            var innerLimit = AtZero(middlePoint, innerPoint);
            return free.Clamp(innerLimit + (innerLimit - outerLimit) * innerPoint.Radius / (outerPoint.Radius - innerPoint.Radius));

            (double Radius, double Free) Read(Point2d uv)
            {
                var along = fixedU ? uv.Y : uv.X;
                var boundary = BoundaryCoordinates(pole.Side, along);
                return (fixedU ? Math.Abs(uv.X - boundary.X) : Math.Abs(uv.Y - boundary.Y), along);
            }

            static double AtZero((double Radius, double Free) outer, (double Radius, double Free) inner) =>
                inner.Free + (inner.Free - outer.Free) * inner.Radius / (outer.Radius - inner.Radius);
        }

        private double FindPoleDirection(PoleBoundary pole, ParameterInterval axis, double seed, Vector3d direction,
            Vector3d offset)
        {
            var side = pole.Side;
            var fixedU = IsConstantPoleU(side);
            var inward = side is SurfaceBoundarySides.MinimumU or SurfaceBoundarySides.MinimumV ? 1 : -1;
            var window = new ParameterInterval(axis.Clamp(seed - axis.Length / 8), axis.Clamp(seed + axis.Length / 8));
            var solver = new LocalSolver1d(AlignmentDerivative, maximumIterations: 24);
            var solved = solver.Solve(seed, 1e-12, window, desiredAccuracy: 8 * DropRoundoff);
            return solved.HasSolution && AlignmentDerivative(solved.Parameter, false, out var sample) && sample.Derivative < 0
                ? solved.Parameter : seed;

            bool AlignmentDerivative(double coordinate, bool _, out LocalFunctionSample sample)
            {
                if (pole.Order > 1 && pole.LeadingRow is { } row)
                    return ReadLeadingRowAlignment(pole.Point, row, coordinate, direction, out sample);
                sample = default;
                var uv = BoundaryCoordinates(side, coordinate);
                // Total-order-four layout: V, VV, VVV, VVVV, U, UV, UVV,
                // UVVV, UU, UUV, UUVV, UUU, UUUV, UUUU.
                Span<Vector3d> partials = stackalloc Vector3d[14];
                surface.EvaluateDerivatives(uv.X, uv.Y, 4, partials, InDomainSide(uv.X, bounds.U), InDomainSide(uv.Y, bounds.V));
                var tangent = partials[fixedU ? 4 : 0].Scale(inward);
                if (!tangent.TryNormalizeDirection(out var unit))
                    return false;
                var speed = tangent.Length;
                var first = partials[5].Scale(inward).Divide(speed);
                var second = partials[fixedU ? 6 : 9].Scale(inward).Divide(speed);
                var scaledOffset = offset.Divide(speed);
                var h = 1 - scaledOffset.Dot(partials[fixedU ? 8 : 1].Divide(speed));
                if (!(h > 0))
                    return false;
                // At a smooth offset pole, maximize D·Sr / sqrt(H), where
                // H = Sr·Sr − (C − pole)·Srr. A normal offset changes H.
                var speedRate = unit.Dot(first);
                var halfHRate = speedRate - .5 * scaledOffset.Dot(partials[fixedU ? 9 : 6].Divide(speed));
                var halfHAcceleration = first.Dot(first) + unit.Dot(second) -
                    .5 * scaledOffset.Dot(partials[10].Divide(speed));
                var ratio = halfHRate / h;
                var ratioRate = halfHAcceleration / h - 2 * ratio * ratio;
                var projection = direction.Dot(unit);
                var projectionRate = direction.Dot(first);
                var value = projectionRate - projection * ratio;
                sample = new(value, direction.Dot(second) - projectionRate * ratio - projection * ratioRate - speedRate * value);
                return double.IsFinite(sample.Value) && double.IsFinite(sample.Derivative);
            }
        }

        private static bool ReadLeadingRowAlignment(Point3d pole, BSplineCurve row, double coordinate,
            Vector3d target, out LocalFunctionSample sample)
        {
            sample = default;
            var jet = row.EvaluateJet(coordinate);
            var ray = jet.Position.OffsetFrom(pole);
            if (!ray.TryNormalizeDirection(out var direction))
                return false;
            var length = ray.Length;
            var first = jet.FirstDerivative.Divide(length);
            var second = jet.SecondDerivative.Divide(length);
            var rate = direction.Dot(first);
            var projection = target.Dot(direction);
            var slope = target.Dot(first);
            sample = new(slope - projection * rate, target.Dot(second) - 2 * rate * slope +
                projection * (3 * rate * rate - first.Dot(first) - direction.Dot(second)));
            return double.IsFinite(sample.Value) && double.IsFinite(sample.Derivative);
        }

        private bool TryEvaluateHigherOrderPoleNormal(Point2d uv, out Vector3d normal)
        {
            foreach (var pole in _higherOrderPoles)
            {
                var free = IsConstantPoleU(pole.Side) ? uv.Y : uv.X;
                if (BoundaryCoordinates(pole.Side, free) != uv)
                    continue;
                var (point, tangent) = pole.LeadingRow!.EvaluateWithDerivative(free);
                if (point.OffsetFrom(pole.Point).TryNormalizeDirection(out var radial) &&
                    tangent.TryNormalizeDirection(out var along) && radial.Cross(along).TryNormalizeDirection(out normal))
                    return true;
            }
            normal = default;
            return false;
        }

        private Vector2d ReadPoleRate(Point2d uv, bool fixedU, CurveDerivatives3d source, Vector3d offset, Vector2d fallback,
            bool varyingNormal)
        {
            Span<Vector3d> partials = stackalloc Vector3d[9];
            surface.EvaluateDerivatives(uv.X, uv.Y, 3, partials,
                InDomainSide(uv.X, bounds.U), InDomainSide(uv.Y, bounds.V));
            var tangent = partials[fixedU ? 3 : 0];
            if (!tangent.TryNormalizeDirection(out var unit))
                return fallback;
            var speed = tangent.Length;
            var transverseSecond = partials[fixedU ? 6 : 1];
            var curvatureFactor = 1 - offset.Divide(speed).Dot(transverseSecond.Divide(speed));
            if (!(curvatureFactor > 0))
                return fallback;
            var rate = (source.FirstDerivative.Dot(unit) / speed) / curvatureFactor;
            if (!double.IsFinite(rate))
                return fallback;
            var freeRate = fixedU ? fallback.Y : fallback.X;
            var mixed = partials[4];
            if (varyingNormal)
            {
                // Differentiate the second normal equation after dividing the
                // collapsed partial by the distance in UV to the pole side.
                var freePartial = offset.Dot(partials[fixedU ? 5 : 7]);
                var radialPartial = .5 * offset.Dot(partials[fixedU ? 7 : 5]) - tangent.Dot(mixed);
                var inferred = -(source.FirstDerivative.Dot(mixed) + radialPartial * rate) / freePartial;
                if (double.IsFinite(inferred))
                    freeRate = inferred;
            }
            else if (offset == default && source.FirstDerivative.Cross(unit).Length <=
                256 * DropRoundoff * source.FirstDerivative.Length)
            {
                // On-surface approaches use the mixed term of the second
                // composition derivative to recover the collapsed UV rate.
                var transverse = mixed.Subtract(unit.Scale(unit.Dot(mixed)));
                if (transverse.TryNormalizeDirection(out var direction))
                {
                    var acceleration = source.SecondDerivative.Subtract(transverseSecond.Scale(rate * rate));
                    var inferred = acceleration.Dot(direction) / (2 * rate * transverse.Length);
                    if (double.IsFinite(inferred))
                        freeRate = inferred;
                }
            }
            return fixedU ? new(rate, freeRate) : new(freeRate, rate);
        }

        private Point2d BoundaryCoordinates(SurfaceBoundarySides side, double free) => side switch
        {
            SurfaceBoundarySides.MinimumU => new(bounds.Min.X, free),
            SurfaceBoundarySides.MinimumV => new(free, bounds.Min.Y),
            SurfaceBoundarySides.MaximumU => new(bounds.Max.X, free),
            _ => new(free, bounds.Max.Y),
        };
    }
}
