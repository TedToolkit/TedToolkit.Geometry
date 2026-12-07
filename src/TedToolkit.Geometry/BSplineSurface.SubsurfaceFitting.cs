// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmBSplineSurface::ApproximateSubSurface and N_ApproxSubSrfWithSrf, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private const double SubsurfacePointTolerance = 1e-7;
    private const double SubsurfaceCosineTolerance = 1e-5;

    /// <summary>Fits a spline patch to a four-sided region of this surface.</summary>
    /// <param name="parameterBoundaries">Four polynomial traces in source UV space, stored in X and Y.</param>
    /// <param name="spatialBoundaries">The four corresponding polynomial spatial edges.</param>
    /// <returns>A polynomial spline over the unit square whose edges use the supplied spatial curves.</returns>
    /// <remarks>
    /// Orient each pair of opposite edges toward increasing patch parameter and supply coincident adjacent corners.
    /// Each edge is normalized to [0, 1]. Boundary correspondence is estimated from its spatial samples.
    /// The fit projects an initial patch's interior samples onto the source and refits with the given edges.
    /// </remarks>
    /// <exception cref="ArgumentException">A boundary is missing or has rational weights.</exception>
    /// <exception cref="ArithmeticException">The correspondence, projection, or fitted basis cannot be computed.</exception>
    public BSplineSurface ApproximateSubsurface(SurfaceBoundaryCurves parameterBoundaries,
        SurfaceBoundaryCurves spatialBoundaries) =>
        FitSubsurface(parameterBoundaries, spatialBoundaries, includeParameterMap: false, out _);

    /// <summary>Fits a four-sided patch and a biquadratic map into the source parameter space.</summary>
    /// <param name="parameterBoundaries">Four polynomial traces in source UV space, stored in X and Y.</param>
    /// <param name="spatialBoundaries">The four corresponding polynomial spatial edges.</param>
    /// <returns>The fitted patch and a spline whose X and Y values approximate the corresponding source U and V.</returns>
    /// <remarks>Both outputs use [0, 1] in each direction. The map interpolates projected UV samples and uses the boundary traces for its edge samples.</remarks>
    /// <exception cref="ArgumentException">A boundary is missing or has rational weights.</exception>
    /// <exception cref="ArithmeticException">The surface or parameter map cannot be computed.</exception>
    public (BSplineSurface Surface, BSplineSurface ParameterMap) ApproximateSubsurfaceWithParameterMap(
        SurfaceBoundaryCurves parameterBoundaries, SurfaceBoundaryCurves spatialBoundaries)
    {
        var result = FitSubsurface(parameterBoundaries, spatialBoundaries, includeParameterMap: true, out var map);
        return (result, map!);
    }

    private BSplineSurface FitSubsurface(SurfaceBoundaryCurves parameterBoundaries,
        SurfaceBoundaryCurves spatialBoundaries, bool includeParameterMap, out BSplineSurface? map)
    {
        var uv = NormalizeSubsurfaceBoundaries(parameterBoundaries, planar: true);
        var edges = NormalizeSubsurfaceBoundaries(spatialBoundaries, planar: false);
        // Edges 0 and 1 vary in patch U, while edges 2 and 3 vary in patch V.
        RaiseLinearSubsurfacePair(edges, 0);
        RaiseLinearSubsurfacePair(edges, 2);
        var controlsU = Math.Max(edges[0].ControlPoints.Length, edges[1].ControlPoints.Length);
        var controlsV = Math.Max(edges[2].ControlPoints.Length, edges[3].ControlPoints.Length);
        var u = UniformSubsurfaceSites(controlsU, Math.Max(edges[0].Degree, edges[1].Degree));
        var v = UniformSubsurfaceSites(controlsV, Math.Max(edges[2].Degree, edges[3].Degree));
        var correspondence = new BSplineCurve[4];
        var points = AllocateSubsurfaceSamples(u.Length, v.Length);
        var domain = ActiveSurfaceBounds;
        SampleSubsurfaceEdges(uv, edges, u, points, 0, v.Length, v.Length - 1, domain, correspondence);
        SampleSubsurfaceEdges(uv, edges, v, points, 2, 1, (u.Length - 1) * v.Length, domain, correspondence);

        var corners = new Point2d[4];
        for (var i = 0; i < 2; i++)
            for (var j = 0; j < 2; j++)
            {
                var sideU = uv[j].Evaluate(i);
                var sideV = uv[2 + i].Evaluate(j);
                corners[2 * i + j] = ClampSubsurfaceUv(new(.5 * (sideU.X + sideV.X), .5 * (sideU.Y + sideV.Y)), domain);
            }

        for (var i = 1; i < u.Length - 1; i++)
            for (var j = 1; j < v.Length - 1; j++)
            {
                var guess = MapSubsurfaceUv(uv, correspondence, corners, u[i], v[j], domain);
                points[i * v.Length + j] = Evaluate(guess.X, guess.Y);
            }
        var uEdges = BSplineCurve.MakeCompatible(edges.AsSpan(0, 2), knotTolerance: 0);
        var vEdges = BSplineCurve.MakeCompatible(edges.AsSpan(2, 2), knotTolerance: 0);
        var initial = FitSubsurfaceGrid(points, u, v, uEdges, vEdges, Math.Min(controlsU, u.Length - 2),
            Math.Min(controlsV, v.Length - 2), allowNewKnots: true);

        u = SubsurfaceGrevilleSites(uEdges[0]);
        v = SubsurfaceGrevilleSites(vEdges[0]);
        points = AllocateSubsurfaceSamples(u.Length, v.Length);
        var mapSamples = includeParameterMap ? new Point3d[points.Length] : null;
        var uvTolerance = double.Hypot(domain.Width, domain.Height) * 1e-7;
        var closedU = IsClosed(SurfaceParameterAxis.U, distanceTolerance: SubsurfacePointTolerance);
        var closedV = IsClosed(SurfaceParameterAxis.V, distanceTolerance: SubsurfacePointTolerance);
        for (var i = 0; i < u.Length; i++)
            for (var j = 0; j < v.Length; j++)
            {
                var index = i * v.Length + j;
                var interiorU = i > 0 && i < u.Length - 1;
                var interiorV = j > 0 && j < v.Length - 1;
                var target = initial.Evaluate(u[i], v[j]);
                if (interiorU && interiorV || mapSamples is not null && (interiorU || interiorV))
                {
                    var guess = MapSubsurfaceUv(uv, correspondence, corners, u[i], v[j], domain);
                    var (projectedPoint, projectedUv) = ProjectSubsurfacePoint(target, guess, domain, closedU, closedV);
                    if (interiorU && interiorV)
                        target = projectedPoint;
                    if (mapSamples is not null)
                    {
                        if (!interiorU || !interiorV)
                        {
                            var edge = !interiorU ? i == 0 ? 2 : 3 : j == 0 ? 0 : 1;
                            var boundaryParameter = interiorU ? u[i] : v[j];
                            var seed = Math.Clamp(correspondence[edge].Evaluate(boundaryParameter).X, 0, 1);
                            projectedUv = ProjectSubsurfaceBoundary(uv[edge], projectedUv, seed, uvTolerance);
                        }
                        projectedUv = ClampSubsurfaceUv(projectedUv, domain);
                        mapSamples[index] = new(projectedUv.X, projectedUv.Y, 0);
                    }
                }
                else if (mapSamples is not null)
                {
                    var corner = corners[(i == 0 ? 0 : 2) + (j == 0 ? 0 : 1)];
                    mapSamples[index] = new(corner.X, corner.Y, 0);
                }
                points[index] = target;
            }
        map = mapSamples is null ? null : InterpolateSubsurfaceMap(mapSamples, u, v);
        return FitSubsurfaceGrid(points, u, v, uEdges, vEdges, uEdges[0].ControlPoints.Length,
            vEdges[0].ControlPoints.Length, allowNewKnots: false);
    }

    private static BSplineSurface InterpolateSubsurfaceMap(Point3d[] samples, double[] u, double[] v)
    {
        var strideU = u.Length > 71 ? 2 : 1;
        var strideV = v.Length > 71 ? 2 : 1;
        if (strideU == 1 && strideV == 1)
            return InterpolateGrid(samples, u, v, 2, 2);
        var reducedU = u.Where((_, index) => index % strideU == 0).ToArray();
        var reducedV = v.Where((_, index) => index % strideV == 0).ToArray();
        var reduced = AllocateSubsurfaceSamples(reducedU.Length, reducedV.Length);
        for (var i = 0; i < reducedU.Length; i++)
            for (var j = 0; j < reducedV.Length; j++)
                reduced[i * reducedV.Length + j] = samples[i * strideU * v.Length + j * strideV];
        return InterpolateGrid(reduced, reducedU, reducedV, 2, 2);
    }

    private static Point3d[] AllocateSubsurfaceSamples(int uCount, int vCount)
    {
        if ((long)uCount * vCount > Array.MaxLength)
            throw new ArithmeticException("The subsurface sample grid exceeds the supported array size.");
        return new Point3d[uCount * vCount];
    }

    private static BSplineCurve[] NormalizeSubsurfaceBoundaries(SurfaceBoundaryCurves curves, bool planar)
    {
        BSplineCurve[] result = [curves.MinimumV, curves.MaximumV, curves.MinimumU, curves.MaximumU];
        for (var i = 0; i < result.Length; i++)
        {
            var edge = result[i];
            ValidateBoundaryCurve(edge);
            if (planar)
                edge = ProjectToUvPlane(edge);
            var fullRange = new ParameterInterval(edge.DomainStart, edge.DomainEnd);
            result[i] = edge.Extract(fullRange).Reparameterize(new(0, 1));
        }
        return result;
    }

    private static void RaiseLinearSubsurfacePair(BSplineCurve[] edges, int first)
    {
        if (edges[first].Degree == 1 && edges[first + 1].Degree == 1)
            edges[first] = edges[first].ElevateDegree(2);
    }

    private static double[] UniformSubsurfaceSites(int controlCount, int degree)
    {
        var spans = Math.Max(degree + 4, controlCount <= 10 ? 8 : controlCount <= 20 ? 17 : 28);
        var sites = new double[spans + 1];
        var increment = 1d / spans;
        for (var i = 1; i < spans; i++)
            sites[i] = i * increment;
        sites[^1] = 1;
        return sites;
    }

    private static double[] SubsurfaceGrevilleSites(BSplineCurve edge)
    {
        var sites = new double[checked(2 * edge.ControlPoints.Length - 1)];
        for (var i = 1; i < edge.ControlPoints.Length; i++)
        {
            sites[2 * i] = edge.GetGrevilleAbscissa(i);
            sites[2 * i - 1] = .5 * (sites[2 * i - 2] + sites[2 * i]);
        }
        return sites;
    }

    private void SampleSubsurfaceEdges(BSplineCurve[] uv, BSplineCurve[] spatial, double[] sites,
        Point3d[] points, int firstEdge, int stride, int separation, Bounds2d domain, BSplineCurve[] correspondence)
    {
        Span<double> length = stackalloc double[2];
        length.Clear();
        for (var side = 0; side < 2; side++)
        {
            var start = side * separation;
            var edge = spatial[firstEdge + side];
            for (var i = 0; i < sites.Length; i++)
            {
                var sample = edge.Evaluate(sites[i]);
                points[start + i * stride] = sample;
                if (i > 0)
                    length[side] += sample.OffsetFrom(points[start + (i - 1) * stride]).Length;
            }
        }
        var longer = length[0] > length[1] ? 0 : 1;
        correspondence[firstEdge + longer] = FitSubsurfaceCorrespondence(uv[firstEdge + longer], sites,
            points, longer * separation, stride, domain);
        var shorter = 1 - longer;
        correspondence[firstEdge + shorter] = length[shorter] <= SubsurfacePointTolerance
            ? correspondence[firstEdge + longer]
            : FitSubsurfaceCorrespondence(uv[firstEdge + shorter], sites, points, shorter * separation, stride, domain);
    }

    private BSplineCurve FitSubsurfaceCorrespondence(BSplineCurve uv, double[] sites, Point3d[] points,
        int start, int stride, Bounds2d domain)
    {
        var coordinates = new Point3d[sites.Length];
        coordinates[^1] = new(1, 0, 0);
        for (var i = 1; i < sites.Length - 1; i++)
        {
            var target = points[start + i * stride];
            var guess = sites[i];
            var initial = Distance(guess);
            var left = guess;
            var right = guess;
            double leftValue, rightValue;
            do
            {
                left = Math.Max(0, left - .02);
                leftValue = Distance(left);
            } while (left > 0 && leftValue <= initial);
            do
            {
                right = Math.Min(1, right + .02);
                rightValue = Distance(right);
            } while (right < 1 && rightValue <= initial);
            if (!(leftValue > initial && rightValue > initial))
                throw new ArithmeticException("A subsurface boundary sample has no bracketed UV correspondence.");
            coordinates[i] = new(FindBracketedMinimum(Distance, left, guess, right, initial, 6e-8, SubsurfacePointTolerance), 0, 0);

            double Distance(double parameter)
            {
                var value = uv.Evaluate(parameter);
                var point = ClampSubsurfaceUv(new(value.X, value.Y), domain);
                return Evaluate(point.X, point.Y).OffsetFrom(target).Length;
            }
        }
        return BSplineCurve.Interpolate(coordinates, sites, degree: 2);
    }

    private static Point2d MapSubsurfaceUv(BSplineCurve[] uv, BSplineCurve[] correspondence, Point2d[] corners,
        double u, double v, Bounds2d domain)
    {
        var u0 = Math.Clamp(correspondence[0].Evaluate(u).X, 0, 1);
        var u1 = Math.Clamp(correspondence[1].Evaluate(u).X, 0, 1);
        var v0 = Math.Clamp(correspondence[2].Evaluate(v).X, 0, 1);
        var v1 = Math.Clamp(correspondence[3].Evaluate(v).X, 0, 1);
        var s = .5 * (u0 + u1);
        var t = .5 * (v0 + v1);
        var bottom = uv[0].Evaluate(u0);
        var top = uv[1].Evaluate(u1);
        var left = uv[2].Evaluate(v0);
        var right = uv[3].Evaluate(v1);
        return ClampSubsurfaceUv(new(Blend(left.X, right.X, bottom.X, top.X,
            corners[0].X, corners[2].X, corners[1].X, corners[3].X), Blend(left.Y, right.Y, bottom.Y, top.Y,
            corners[0].Y, corners[2].Y, corners[1].Y, corners[3].Y)), domain);

        double Blend(double a, double b, double c, double d, double ca, double cb, double cc, double cd) =>
            (1 - s) * a + s * b + (1 - t) * c + t * d -
            (1 - s) * (1 - t) * ca - s * (1 - t) * cb - (1 - s) * t * cc - s * t * cd;
    }

    private static Point2d ClampSubsurfaceUv(Point2d point, Bounds2d domain) =>
        new(Math.Clamp(point.X, domain.Min.X, domain.Max.X), Math.Clamp(point.Y, domain.Min.Y, domain.Max.Y));
}
