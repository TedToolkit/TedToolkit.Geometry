// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts intersect/surface_drop_lib/p2.rs::DropPt::{get_next_point,set_properties}
// and intersect/surface_drop_lib/p1.rs::DropPt::check_seam_jump for a regular, singly closed spline.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private sealed partial class CurveDropTrace
    {
        private enum NativePointStatus
        {
            Failed,
            Success,
            OutsideOfDomain,
            BadSurfacePoint,
            NotWithinTolerance,
            NotConverging,
            BadTangentDrop,
            NoFoot,
        }

        private readonly record struct NativeSeamPoint(double Parameter, Point2d Uv)
        {
            public CurveDerivatives3d Source { get; init; }
            public Vector2d Rate { get; init; }
            public Point3d LiftedPoint { get; init; }
            public double Distance { get; init; }
            public double Deviation { get; init; }
            public bool? GoodDrop { get; init; }
            public bool? OnBoundary { get; init; }
            public bool? OnSeam { get; init; }
            public bool? LeavingDomain { get; init; }
            public bool? EnteringDomain { get; init; }
            public bool OnKnotLineU { get; init; }
            public bool OnKnotLineV { get; init; }
            public bool? FromLeftU { get; init; }
            public bool? FromLeftV { get; init; }
            public NativePointStatus Status { get; init; }
        }

        private NativePointStatus TryNextNativeSeamPoint(NativeSeamPoint start, double parameter, bool closedU,
            out NativeSeamPoint end, bool checkSeamJump = true)
        {
            cancellationToken.ThrowIfCancellationRequested();
            end = new(parameter, start.Uv);
            var scaledZero = Math.Max(SurfaceEffectiveZero * (1 + bounds.Width), SurfaceEffectiveZero * (1 + bounds.Height));
            if (!bounds.Contains(start.Uv, scaledZero))
                return Finish(ref end, NativePointStatus.BadSurfacePoint);
            if (start.OnBoundary != false && start.LeavingDomain != false)
                return Finish(ref end, NativePointStatus.OutsideOfDomain);

            var jet = surface.EvaluateJet(start.Uv.X, start.Uv.Y, NativeDropSide(start.FromLeftU), NativeDropSide(start.FromLeftV));
            var ut = start.Rate.X;
            var vt = start.Rate.Y;
            var first = jet.DerivativeUU.Scale(ut).Scale(ut);
            var mixed = jet.DerivativeUV.Scale(2).Scale(ut).Scale(vt);
            var last = jet.DerivativeVV.Scale(vt).Scale(vt);
            var remainder = start.Source.SecondDerivative.Subtract(first.Add(mixed).Add(last));
            TryNativeLinearCombination(jet.DerivativeU, jet.DerivativeV, remainder, out var uvAcceleration);
            var dt = parameter - start.Parameter;
            var guess = new Point2d(start.Uv.X + dt * ut, start.Uv.Y + dt * vt);
            var squareStep = dt * dt / 2;
            guess = new(guess.X + uvAcceleration.X * squareStep, guess.Y + uvAcceleration.Y * squareStep);
            if (Math.Abs(guess.X - start.Uv.X) > 1.5 * bounds.Width || Math.Abs(guess.Y - start.Uv.Y) > 1.5 * bounds.Height)
                guess = start.Uv;
            guess = Clamp(guess);

            var source = curve.EvaluateJet(parameter, SplineKnotSide.Left);
            end = end with { Uv = guess, Source = source };
            Point2d solution;
            if (_useNativeRestrictedChart)
            {
                if (!TryReadNativeRestrictedLocalPoint(source.Position, guess, out solution))
                    throw new NativeRestrictedPointUnsupportedException();
            }
            else if (!checkSeamJump || !ReadNativeLocalSeamPoint(source.Position, guess, closedU, out solution))
            {
                if (!surface.TrySolvePointFromSeed(source.Position, guess, SurfacePointQuery.Closest, SurfaceEffectiveZero,
                        bounds, out var local))
                    return Finish(ref end, NativePointStatus.NoFoot);
                solution = local.Parameters;
            }

            for (var attempt = 0; attempt < 2; attempt++)
            {
                if (attempt != 0 && _useNativeRestrictedChart)
                    throw new NativeRestrictedPointUnsupportedException();
                if (attempt != 0 && !TryReadNativeGlobalRetry(source.Position, end.Uv, out solution))
                    break;

                end = end with { Uv = solution, Source = source };
                if (checkSeamJump && !TryCorrectNativeSeamJump(start, closedU, solution, out solution))
                    return Finish(ref end, NativePointStatus.OutsideOfDomain);

                end = ReadNativeSeamPoint(parameter, solution, source, reverseTangent: true);
                if (end.Status == NativePointStatus.Success)
                    break;
            }
            return end.Status;

            static NativePointStatus Finish(ref NativeSeamPoint point, NativePointStatus status)
            {
                point = point with { Status = status };
                return status;
            }
        }

        private bool TryReadNativeGlobalRetry(Point3d point, Point2d previous, out Point2d uv)
        {
            // Native Minimize/All has its own cache ordering. The existing managed closest
            // query supplies equivalent minima in UV order before applying the same retry rule.
            var solutions = surface.SolvePoint(point, new(DistanceTolerance: SurfaceEffectiveZero), bounds);
            uv = previous;
            if (solutions.Length == 0)
                return false;

            uv = solutions[0].Parameters.Min;
            var difference = Math.Abs(uv.X - previous.X) + Math.Abs(uv.Y - previous.Y);
            for (var i = 1; i < solutions.Length; i++)
            {
                var candidate = solutions[i].Parameters.Min;
                var next = Math.Abs(candidate.X - previous.X) + Math.Abs(candidate.Y - previous.Y);
                if (next < difference && solutions[i].Distance < tolerance)
                {
                    uv = candidate;
                    difference = next;
                }
            }
            return new Vector2d(uv.X - previous.X, uv.Y - previous.Y).LengthSquared > SurfaceEffectiveZero * SurfaceEffectiveZero;
        }

        private bool TryCorrectNativeSeamJump(NativeSeamPoint start, bool closedU, Point2d candidate, out Point2d uv)
        {
            uv = candidate;
            var axis = closedU ? surface.ActiveSurfaceBounds.U : surface.ActiveSurfaceBounds.V;
            var coordinate = closedU ? candidate.X : candidate.Y;
            var delta = coordinate - (closedU ? start.Uv.X : start.Uv.Y);
            if (Math.Abs(delta) <= axis.Length / 2)
                return true;

            var (startPoint, du, dv) = surface.EvaluateWithDerivatives(start.Uv.X, start.Uv.Y,
                NativeDropSide(start.FromLeftU), NativeDropSide(start.FromLeftV));
            var candidatePoint = surface.Evaluate(candidate.X, candidate.Y);
            var step = candidatePoint.OffsetFrom(startPoint);
            var across = closedU ? du : dv;
            var along = closedU ? dv : du;
            var acrossStep = step.Cross(along);
            var expected = across.Cross(along).Scale(delta);
            var crosses = acrossStep.Dot(expected) < -2 * acrossStep.LengthSquared;
            var alongSeam = start.OnSeam == true && start.EnteringDomain == false && start.LeavingDomain == false;
            if (!crosses && !alongSeam)
                return true;

            var opposite = coordinate > axis.Midpoint ? axis.Min : axis.Max;
            var snapped = closedU ? new Point2d(opposite, candidate.Y) : new Point2d(candidate.X, opposite);
            var limit = crosses ? tolerance : Math.Min(tolerance, 1e-6 * (1 + step.Length));
            if (surface.Evaluate(snapped.X, snapped.Y).OffsetFrom(candidatePoint).Length <= limit)
            {
                uv = snapped;
                return true;
            }
            return !crosses;
        }

        private NativeSeamPoint ReadNativeSeamPoint(double parameter, Point2d uv, SplineKnotSide curveSide,
            bool reverseTangent = false) =>
            ReadNativeSeamPoint(parameter, uv, curve.EvaluateJet(parameter, curveSide), reverseTangent);

        private NativeSeamPoint ReadNativeSeamPoint(double parameter, Point2d uv, CurveDerivatives3d source,
            bool reverseTangent)
        {
            var (settled, onKnotU, onKnotV) = SettleNativeDropKnot(uv);
            var tangent = reverseTangent ? source.FirstDerivative.Scale(-1) : source.FirstDerivative;
            var (_, mapU, mapV) = surface.EvaluateWithDerivatives(settled.X, settled.Y);
            var fromLeftU = mapU.Dot(tangent) >= 0;
            var fromLeftV = mapV.Dot(tangent) >= 0;
            if ((onKnotU || onKnotV) && TryDropNativeVector(mapU, mapV, tangent, out var directionalRate))
            {
                if (onKnotU)
                    fromLeftU = directionalRate.X >= 0;
                if (onKnotV)
                    fromLeftV = directionalRate.Y >= 0;
            }

            var sideU = NativeDropSide(fromLeftU);
            var sideV = NativeDropSide(fromLeftV);
            var at = surface.EvaluateJet(settled.X, settled.Y, sideU, sideV);
            var point = new NativeSeamPoint(parameter, settled)
            {
                Source = source with { FirstDerivative = tangent },
                LiftedPoint = at.Position,
                FromLeftU = fromLeftU,
                FromLeftV = fromLeftV,
                OnKnotLineU = onKnotU,
                OnKnotLineV = onKnotV,
            };
            if (!surface.TryEvaluateNormal(settled.X, settled.Y, out var normal, sideU, sideV))
                return point with { Status = NativePointStatus.BadSurfacePoint };

            var natural = surface.ActiveSurfaceBounds;
            var zoneU = MapNativeDropTolerance(Brep.DefaultTolerance, mapU.Length, natural.Width);
            var zoneV = MapNativeDropTolerance(Brep.DefaultTolerance, mapV.Length, natural.Height);
            var lowU = settled.X < bounds.U.Min + zoneU;
            var lowV = settled.Y < bounds.V.Min + zoneV;
            var onU = lowU || settled.X > bounds.U.Max - zoneU;
            var onV = lowV || settled.Y > bounds.V.Max - zoneV;
            var entering = false;
            var leaving = false;
            var tangentSquare = tangent.LengthSquared;
            if (onU && at.DerivativeU.LengthSquared * tangentSquare > 1e-24)
                (leaving, entering) = ReadNativeBoundaryDirection(normal, at.DerivativeV, tangent, lowU);
            if (onV && at.DerivativeV.LengthSquared * tangentSquare > 1e-24)
                (leaving, entering) = ReadNativeBoundaryDirection(normal, at.DerivativeU, tangent, !lowV);

            // The standalone drop's zone tolerance locates the boundary; the fit tolerance tests seam membership.
            var onSeam = (onU || onV) && (_useNativeRestrictedChart
                ? surface.FindSeam(settled, tolerance).Directions != SurfaceSeamDirections.None
                : IsClosed(alongU: true) && NearNativeDropBoundary(settled.X, natural.U, MapNativeDropTolerance(tolerance, mapU.Length, natural.Width)) ||
                  IsClosed(alongU: false) && NearNativeDropBoundary(settled.Y, natural.V, MapNativeDropTolerance(tolerance, mapV.Length, natural.Height)));

            var gap = source.Position.OffsetFrom(at.Position);
            var distance = gap.Dot(normal) / normal.LengthSquared;
            var dev = source.Position.OffsetFrom(at.Position.Along(normal, distance)).Length;
            var scaledTolerance = Math.Max(1, distance) * tolerance;
            var good = dev < scaledTolerance;
            if (!onU && !onV && !good && dev < 1000 * scaledTolerance)
            {
                var max = 0d;
                var min = 0d;
                if (at.TryGetCurvature(out var curvatures))
                {
                    max = curvatures.MaximumPrincipalCurvature;
                    min = curvatures.MinimumPrincipalCurvature;
                }
                var firstCenter = at.Position.Along(normal, max);
                var secondCenter = at.Position.Along(normal, min);
                var scale = Math.Max(Math.Max(Math.Abs(max) * firstCenter.OffsetFrom(source.Position).Length,
                    Math.Abs(min) * secondCenter.OffsetFrom(source.Position).Length), 5);
                good = dev < scale * tolerance;
            }

            point = point with
            {
                Distance = distance,
                Deviation = dev,
                GoodDrop = good,
                OnBoundary = onU || onV,
                OnSeam = onSeam,
                LeavingDomain = leaving,
                EnteringDomain = entering,
            };
            if (tangent.Length < SurfaceEffectiveZero || ReadNativeDropAngle(tangent, normal) * (180 / Math.PI) < 3)
                return point with { GoodDrop = false };

            // The carrier of the tangent solve is the offset at this sample's signed normal gap.
            // The first derivatives of S + h N give the same regular offset tangent plane.
            // The native state above describes the returned natural-domain UV. Only
            // the offset derivative solve and retained UV use the working rectangle.
            var fittedUv = Clamp(settled);
            var offset = gap.Dot(normal);
            Vector3d offsetU;
            Vector3d offsetV;
            if (_useNativeStepOffsetEvaluation || _useNativeRestrictedChart)
            {
                if (!TryReadNativeStepOffsetTangents(fittedUv, offset, sideU, sideV, onKnotU || onKnotV, out offsetU, out offsetV))
                    return point;
            }
            else
            {
                if (fittedUv != settled)
                    at = surface.EvaluateJet(fittedUv.X, fittedUv.Y, sideU, sideV);
                if (!surface.TryEvaluateNormalDerivatives(fittedUv.X, fittedUv.Y, out var dNormal, sideU, sideV))
                    return point;
                offsetU = at.DerivativeU.Add(dNormal.DerivativeU.Scale(offset));
                offsetV = at.DerivativeV.Add(dNormal.DerivativeV.Scale(offset));
            }
            if (!TryDropNativeVector(offsetU, offsetV, tangent, out var rate))
                return point;

            var projectedTangent = tangent.Subtract(normal.Scale(tangent.Dot(normal)));
            var projectedLength = projectedTangent.Length;
            var offsetTangent = offsetU.Scale(rate.X).Add(offsetV.Scale(rate.Y));
            var speed = offsetTangent.Length;
            var ratio = projectedLength > SurfaceEffectiveZero ? speed / projectedLength :
                speed < SurfaceEffectiveZero ? 1 : 10_000;
            var goodTangent = rate.LengthSquared >= SurfaceEffectiveZero * SurfaceEffectiveZero &&
                ReadNativeDropAngle(projectedTangent, offsetTangent) * (180 / Math.PI) < 3 && ratio is > .5 and < 2;
            var outcome = !good ? NativePointStatus.NotWithinTolerance :
                goodTangent ? NativePointStatus.Success : NativePointStatus.BadTangentDrop;

            return point with
            {
                Uv = fittedUv,
                Source = source,
                Rate = reverseTangent ? new(-rate.X, -rate.Y) : rate,
                LeavingDomain = reverseTangent ? entering : leaving,
                EnteringDomain = reverseTangent ? leaving : entering,
                Status = outcome,
            };
        }

        private (Point2d Uv, bool OnU, bool OnV) SettleNativeDropKnot(Point2d uv)
        {
            DropKnotLine? lineU = null;
            DropKnotLine? lineV = null;
            var near = uv;
            foreach (var line in _dropKnotLines)
            {
                var axis = line.AlongU ? surface.KnotsU : surface.KnotsV;
                var zero = DropKnotDomainZero * (axis[^1] - axis[0]);
                if (Math.Abs(line.Offset(uv)) > zero)
                    continue;
                if (line.AlongU && lineU is null)
                {
                    lineU = line;
                    near = line.Snap(near);
                }
                if (!line.AlongU && lineV is null)
                {
                    lineV = line;
                    near = line.Snap(near);
                }
            }
            var onU = lineU is { } u && TurnsAtDropKnot(u, near);
            var onV = lineV is { } v && TurnsAtDropKnot(v, near);
            return (new(onU ? near.X : uv.X, onV ? near.Y : uv.Y), onU, onV);
        }

        private static SplineKnotSide NativeDropSide(bool? fromLeft) =>
            fromLeft != false ? SplineKnotSide.Right : SplineKnotSide.Left;

        private static double MapNativeDropTolerance(double modelTolerance, double length, double width) =>
            length < SurfaceEffectiveZero ? width / 100 : modelTolerance / length;

        private static bool NearNativeDropBoundary(double x, ParameterInterval axis, double zone) =>
            Math.Abs(x - axis.Min) <= zone || Math.Abs(x - axis.Max) <= zone;

        private static (bool Leaving, bool Entering) ReadNativeBoundaryDirection(Vector3d normal, Vector3d along,
            Vector3d tangent, bool positiveIsLeaving)
        {
            var first = normal.Cross(along).Cross(normal);
            var second = normal.Cross(tangent).Cross(normal);
            var angle = 0d;
            if (first.LengthSquared >= 1e-22 && second.LengthSquared >= 1e-22)
            {
                angle = ReadNativeDropAngle(first, second);
                if (first.Cross(second).Dot(normal) < 0)
                    angle = 2 * Math.PI - angle;
            }
            var limit = Math.PI / 6;
            var positive = Between(angle, limit, Math.PI - limit);
            var negative = Between(angle, Math.PI + limit, 2 * Math.PI - limit);
            return positiveIsLeaving ? (positive, negative) : (negative, positive);

            static bool Between(double value, double low, double high)
            {
                var zero = SurfaceEffectiveZero * (1 + Math.Max(Math.Abs(low), Math.Abs(high)));
                return low + zero < value && value < high - zero;
            }
        }

        private static double ReadNativeDropAngle(Vector3d first, Vector3d second)
        {
            var a = first.LengthSquared;
            var b = second.LengthSquared;
            if (a <= 1e-24 || b <= 1e-24)
                return 0;
            var dot = first.Dot(second);
            var dotSquare = dot * dot / a / b;
            if (dotSquare < .81)
                return Math.Acos((dot < 0 ? -1 : 1) * Math.Sqrt(dotSquare));
            var sine = Math.Sqrt(first.Cross(second).LengthSquared / a / b);
            var acute = Math.Asin(Math.Min(sine, 1));
            return dot < 0 ? Math.PI - acute : acute;
        }

        private static bool TryDropNativeVector(Vector3d du, Vector3d dv, Vector3d vector, out Vector2d rate)
        {
            rate = default;
            if (du.LengthSquared < 1e-24 || dv.LengthSquared < 1e-24)
                return true;
            var u = du.LengthSquared < SurfaceEffectiveZero ? du.Divide(du.Length) : du;
            var v = dv.LengthSquared < SurfaceEffectiveZero ? dv.Divide(dv.Length) : dv;
            var cross = u.Cross(v);
            if (cross.LengthSquared < 1e-24 || !cross.TryNormalizeDirection(out var normal))
                return false;
            if (TryNativeLinearCombination(du, dv, vector, out rate) || vector.LengthSquared < 1e-24)
                return true;

            // The fallback solves in the plane formed by the short-tangent directions.
            var x = u.Divide(u.Length);
            var y = normal.Cross(x);
            if (!Vector3d.TrySolveLinearEquations(new(x.Dot(u), x.Dot(v), x.Dot(vector)),
                    new(y.Dot(u), y.Dot(v), y.Dot(vector)), out var projected))
                return false;
            rate = new(projected.X, projected.Y);
            return true;
        }

        private static bool TryNativeLinearCombination(Vector3d u, Vector3d v, Vector3d vector, out Vector2d rate)
        {
            rate = default;
            var a00 = u.Dot(u);
            var a01 = u.Dot(v);
            var a11 = v.Dot(v);
            var determinant = a00 * a11 - a01 * a01;
            var b0 = u.Dot(vector);
            var b1 = v.Dot(vector);
            var first = b0 * a11 - b1 * a01;
            var second = a00 * b1 - a01 * b0;
            if (determinant == 0 || Math.Abs(determinant) < Math.Abs(first) * SurfaceEffectiveZero ||
                Math.Abs(determinant) < Math.Abs(second) * SurfaceEffectiveZero)
                return false;
            var uRate = first / determinant;
            var vRate = second / determinant;
            if (!double.IsFinite(uRate) || !double.IsFinite(vRate))
                return false;
            rate = new(uRate, vRate);
            return true;
        }
    }
}
