// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the caps, on_definition and joint_removed in surface/extend/analytic.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public static partial class CertifiedSurfaceExtensions
{
    private enum RadialKind
    {
        Ruling,
        Sphere,
        Torus,
    }

    private readonly record struct RadialContinuation(Frame3d Frame, RadialKind Kind, double Radius, double Minor, double Slope)
    {
        public static RadialContinuation? From(ISurface3d source) => source switch
        {
            CylinderSurface3d cylinder => new(cylinder.Frame, RadialKind.Ruling, cylinder.Radius, 0, 0),
            ConeSurface3d cone => new(cone.Frame, RadialKind.Ruling, cone.RadiusAtOrigin, 0, cone.Slope),
            SphereSurface3d sphere => new(sphere.Frame, RadialKind.Sphere, sphere.Radius, 0, 0),
            TorusSurface3d torus => new(torus.Frame, RadialKind.Torus, torus.MajorRadius, torus.MinorRadius, 0),
            ToroidalSurface3d { MajorRadius: > 0 } torus => new(torus.Frame, RadialKind.Torus, torus.MajorRadius, torus.MinorRadius, 0),
            _ => null,
        };

        public double GetLimit(ISurface3d original, SurfaceSplineForm form, Bounds2d chart, Bounds2d measured, bool alongU, bool low)
        {
            if (alongU)
            {
                var sample = new Point2d(form.ModeledDomain.Midpoint.X, measured.Midpoint.Y);
                var profile = form.ToAnalyticParameters(sample).Y;
                var rate = GetAnalyticScale(original, alongU: true, profile)!.Value;
                return .25 * (Math.Tau - chart.Width) * double.Lerp(rate.Low, rate.High, .5);
            }
            var edge = SideCoordinate(chart, alongU: false, low);
            return Kind switch
            {
                RadialKind.Sphere => Radius * Math.Abs((low ? -Math.PI / 2 : Math.PI / 2) - edge),
                RadialKind.Torus => Minor * (Math.Tau - chart.Height),
                RadialKind.Ruling when (low && Slope > 0) || (!low && Slope < 0) =>
                    Math.Abs(-Radius / Slope - edge) * double.Hypot(1, Slope),
                _ => double.PositiveInfinity,
            };
        }

        public (BSplineSurface Surface, double SourceError, double ConstructionError)? Reconstruct(BSplineSurface candidate,
            bool alongU, bool low)
        {
            var degree = alongU ? candidate.DegreeU : candidate.DegreeV;
            if (degree != (!alongU && Kind == RadialKind.Ruling ? 1 : 2) || candidate.Weights.IsEmpty)
                return null;
            var count = alongU ? candidate.ControlPointCountU : candidate.ControlPointCountV;
            var width = alongU ? candidate.ControlPointCountV : candidate.ControlPointCountU;
            var joint = low ? degree : count - degree - 1;
            var sign = low ? -1 : 1;
            var points = candidate.ControlPoints.ToArray();
            var weights = candidate.Weights.ToArray();
            var axis = Frame.ZAxis;
            var origin = Frame.Origin;
            if (degree == 1)
            {
                var firstHeight = candidate.KnotsV[joint + 1];
                var lastHeight = low ? candidate.DomainV.Start : candidate.DomainV.End;
                var radius = Radius + Slope * firstHeight;
                var continuedRadius = Math.Max(0, Radius + Slope * lastHeight);
                if (!(radius > 0))
                    return null;
                for (var r = 0; r < width; r++)
                {
                    var j = Index(joint, r);
                    var k = Index(joint + sign, r);
                    var radial = RadialOffset(points[j]).Divide(radius);
                    points[k] = origin.Along(axis, lastHeight).Along(radial, continuedRadius);
                    weights[k] = weights[j];
                }
            }
            else
            {
                var reference = -1;
                var radius = alongU ? 0d : double.PositiveInfinity;
                for (var r = 0; r < width; r++)
                {
                    var value = RadialOffset(points[Index(joint, r)]).Length;
                    if (alongU ? value > radius : value < radius)
                    {
                        reference = r;
                        radius = value;
                    }
                }
                if (reference < 0 || !(radius > 0))
                    return null;
                var jRef = Index(joint, reference);
                var endRef = Index(joint + sign * degree, reference);
                var ratio = weights[endRef] / weights[jRef];
                if (!(ratio > 0 && double.IsFinite(ratio)))
                    return null;

                double delta;
                var a = 0d;
                var b = 0d;
                var major = Kind == RadialKind.Torus ? Radius : 0;
                if (alongU)
                {
                    var from = RadialOffset(points[jRef]);
                    var to = RadialOffset(points[endRef]);
                    delta = Math.Atan2(axis.Dot(from.Cross(to)), from.Dot(to));
                }
                else
                {
                    var direction = RadialOffset(points[jRef]).Divide(radius);
                    var from = points[jRef].OffsetFrom(origin);
                    var to = points[endRef].OffsetFrom(origin);
                    a = direction.Dot(from) - major;
                    b = axis.Dot(from);
                    var x = direction.Dot(to) - major;
                    var y = axis.Dot(to);
                    delta = Math.Atan2(a * y - b * x, a * x + b * y);
                }
                var (sin, cos) = Math.SinCos(delta);
                var (sinHalf, cosHalf) = Math.SinCos(delta * .5);
                if (!(cosHalf > 0 && Math.Abs(delta) < Math.PI))
                    return null;
                var middleRatio = cosHalf * Math.Sqrt(ratio);
                for (var r = 0; r < width; r++)
                {
                    var j = Index(joint, r);
                    var first = Index(joint + sign, r);
                    var second = Index(joint + sign * 2, r);
                    var point = points[j];
                    var radial = RadialOffset(point);
                    if (alongU)
                    {
                        var center = origin.Along(axis, axis.Dot(point.OffsetFrom(origin)));
                        var tangent = axis.Cross(radial);
                        points[first] = center.Along(radial.Add(tangent.Scale(sinHalf / cosHalf)), 1);
                        points[second] = center.Along(radial, cos).Along(tangent, sin);
                    }
                    else
                    {
                        var template = radial.Divide(radius);
                        points[first] = origin.Along(axis, a * (sinHalf / cosHalf) + b)
                            .Along(template, a - b * (sinHalf / cosHalf) + major);
                        points[second] = origin.Along(axis, a * sin + b * cos)
                            .Along(template, a * cos - b * sin + major);
                    }
                    weights[first] = weights[j] * middleRatio;
                    weights[second] = weights[j] * ratio;
                }
            }

            var anchor = new RoundedVector3d(candidate.ControlPoints[Index(joint, 0)]);
            var position = 0d;
            var weight = 0d;
            var reach = 0d;
            var minimumWeight = double.PositiveInfinity;
            for (var r = 0; r < width; r++)
            for (var k = 0; k <= degree; k++)
            {
                var index = Index(joint + sign * k, r);
                var old = new RoundedVector3d(candidate.ControlPoints[index]);
                if (!(points[index].IsFinite && weights[index] > 0 && double.IsFinite(weights[index])))
                    return null;
                position = Math.Max(position, (new RoundedVector3d(points[index]) - old).Length().High);
                weight = Math.Max(weight, ((Interval)weights[index]).TightSubtract(candidate.Weights[index]).Magnitude);
                reach = Math.Max(reach, (old - anchor).Length().High);
                minimumWeight = Math.Min(minimumWeight, weights[index]);
            }
            var displacement = ((Interval)position + 2 * (Interval)reach * weight / minimumWeight).High;
            if (!double.IsFinite(displacement))
                return null;
            var rebuilt = BSplineSurface.CreateUnclamped(candidate.DegreeU, candidate.DegreeV, points, candidate.KnotsU,
                candidate.KnotsV, weights);
            if (degree != 1)
                return (rebuilt, 0, displacement);
            var (merged, rounding) = MergeRulings(rebuilt);
            return (merged, rounding, ((Interval)displacement).TightAdd(rounding).High);

            int Index(int coordinate, int row) => alongU ? coordinate * width + row : row * count + coordinate;

            Vector3d RadialOffset(Point3d point)
            {
                var offset = point.OffsetFrom(origin);
                return offset.Subtract(axis.Scale(offset.Dot(axis)));
            }
        }

        private static (BSplineSurface Surface, double Change) MergeRulings(BSplineSurface source)
        {
            var width = source.ControlPointCountV;
            var points = new Point3d[2 * source.ControlPointCountU];
            var weights = new double[points.Length];
            var (start, end) = source.DomainV;
            var span = ((Interval)end).TightSubtract(start);
            var error = 0d;
            for (var u = 0; u < source.ControlPointCountU; u++)
            {
                var row = u * width;
                var w = source.Weights[row];
                for (var v = 1; v < width; v++)
                    if (source.Weights[row + v] != w)
                        return (source, 0);
                var lower = points[u * 2] = source.ControlPoints[row];
                var upper = points[u * 2 + 1] = source.ControlPoints[row + width - 1];
                weights[u * 2] = weights[u * 2 + 1] = w;
                var origin = new RoundedVector3d(lower);
                var chord = new RoundedVector3d(upper) - origin;
                // In a degree-one spline each interior control lies at its own inner knot.
                // Compare the merged span at those knots in differences from its first point.
                for (var v = 1; v < width - 1; v++)
                {
                    var fraction = ((Interval)source.KnotsV[v + 1]).TightSubtract(start).TightDivide(span);
                    var actual = new RoundedVector3d(source.ControlPoints[row + v]) - origin;
                    error = Math.Max(error, (actual - chord * fraction).Length().High);
                }
            }
            return (BSplineSurface.CreateUnclamped(source.DegreeU, 1, points, source.KnotsU,
                [start, start, end, end], weights), error);
        }
    }
}
