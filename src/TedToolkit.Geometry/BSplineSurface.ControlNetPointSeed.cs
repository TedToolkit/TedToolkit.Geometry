// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the control-net triangle, leg and seam guesses in surface/surface_point_solve/p1.rs.

namespace TedToolkit.Geometry;

internal readonly record struct SurfaceControlNetPointSeed(Point2d Parameters, int IndexU, int IndexV,
    double Distance, double AverageSpacing, bool IsSuspicious, int CellsExamined);

public sealed partial class BSplineSurface
{
    private const double ControlNetZero = 1e-12;
    private const double ControlNetParameterZero = 1e-6;

    internal SurfaceControlNetPointSeed ReadControlNetPointSeed(Point3d target, Bounds2d bounds) =>
        ReadControlNetPointSeed(target, bounds, GetDropScale(target));

    private SurfaceControlNetPointSeed ReadControlNetPointSeed(Point3d target, Bounds2d bounds, double scale)
    {
        var countU = ControlPointCountU;
        var countV = ControlPointCountV;
        var modelZero = ControlNetZero / scale;
        var distance = double.PositiveInfinity;
        var local = default(Point2d);
        var bestU = 0;
        var bestV = 0;
        var sum = 0d;
        long spans = 0;
        var suspicious = _weights.Length != 0;
        var blocks = ReadControlCellBlocks(target);
        var examined = 0;
        for (var i = 0; i < countU; i++)
        for (var j = 0; j < countV; j++)
        {
            var point = ReadRelativeControl(i, j, target, scale);
            if (!suspicious && !IsRegularGridSite(i, j, point))
                suspicious = true;
            if (i + 1 == countU && j + 1 == countV)
                continue;

            var u = i + 1 < countU ? ReadRelativeControl(i + 1, j, target, scale) : default;
            var v = j + 1 < countV ? ReadRelativeControl(i, j + 1, target, scale) : default;
            if (i + 1 < countU)
            {
                sum += u.Subtract(point).Length;
                spans++;
            }
            if (j + 1 < countV)
            {
                sum += v.Subtract(point).Length;
                spans++;
            }
            if (blocks.Length == 0 && i + 1 < countU && j + 1 < countV)
                TestControlCell(i, j, point, u, v);
        }

        if (blocks.Length > 0)
        {
            var first = 0;
            var lower = double.PositiveInfinity;
            for (var i = 0; i < blocks.Length; i++)
            {
                var candidate = ControlCellLowerDistance(blocks[i], target, scale);
                if (candidate < lower)
                    (first, lower) = (i, candidate);
            }
            TestBlock(first);
            for (var i = 0; i < blocks.Length; i++)
                if (i != first && ControlCellLowerDistance(blocks[i], target, scale) <= distance)
                    TestBlock(i);
        }

        (bestU, bestV) = ChooseControlNetSeam(bestU, bestV, target, scale);
        var start = GetGrevilleCoordinates(bestU, bestV);
        var uParameter = local.X > ControlNetParameterZero && bestU + 1 < countU
            ? double.Lerp(start.X, GetGrevilleCoordinates(bestU + 1, bestV).X, local.X) : start.X;
        var vParameter = local.Y > ControlNetParameterZero && bestV + 1 < countV
            ? double.Lerp(start.Y, GetGrevilleCoordinates(bestU, bestV + 1).Y, local.Y) : start.Y;
        return new(bounds.Clamp(new(uParameter, vParameter)), bestU, bestV, distance * scale, sum / spans * scale, suspicious, examined);

        void TestBlock(int block)
        {
            var start = block * ControlCellsPerBlock;
            var end = start + Math.Min(ControlCellsPerBlock, (countU - 1) * (countV - 1) - start);
            for (var cell = start; cell < end; cell++)
            {
                var i = cell / (countV - 1);
                var j = cell % (countV - 1);
                TestControlCell(i, j, ReadRelativeControl(i, j, target, scale),
                    ReadRelativeControl(i + 1, j, target, scale), ReadRelativeControl(i, j + 1, target, scale));
            }
        }

        void TestControlCell(int i, int j, Vector3d point, Vector3d u, Vector3d v)
        {
            examined++;
            var opposite = ReadRelativeControl(i + 1, j + 1, target, scale);
            var first = ReadControlTriangle(point, u, v, modelZero);
            var second = ReadControlTriangle(opposite, v, u, modelZero);
            var nearest = first.Distance <= second.Distance ? first : (second.Distance,
                Parameters: new Point2d(1 - second.Parameters.X, 1 - second.Parameters.Y));
            // The closest block can visit a later equal-distance cell ahead of the original row order.
            if (nearest.Distance < distance || nearest.Distance == distance && double.IsFinite(distance) &&
                (i < bestU || i == bestU && j < bestV))
            {
                (distance, local) = nearest;
                bestU = i;
                bestV = j;
            }
        }

        bool IsRegularGridSite(int i, int j, Vector3d point)
        {
            var nextU = i + 1 < countU ? ReadRelativeControl(i + 1, j, target, scale).Subtract(point) : default;
            var nextV = j + 1 < countV ? ReadRelativeControl(i, j + 1, target, scale).Subtract(point) : default;
            var uLength = nextU.Length;
            var vLength = nextV.Length;
            if (i > 0 && i + 1 < countU)
            {
                var previous = point.Subtract(ReadRelativeControl(i - 1, j, target, scale));
                if (previous.Length <= modelZero || uLength <= modelZero)
                    return j == 0 || j + 1 == countV;
                if (previous.Divide(previous.Length).Dot(nextU.Divide(uLength)) < -.61)
                    return false;
            }
            if (j > 0 && j + 1 < countV)
            {
                var previous = point.Subtract(ReadRelativeControl(i, j - 1, target, scale));
                if (previous.Length <= modelZero || vLength <= modelZero)
                    return i == 0 || i + 1 == countU;
                if (previous.Divide(previous.Length).Dot(nextV.Divide(vLength)) < -.61)
                    return false;
            }
            if (i + 1 == countU || j + 1 == countV)
                return true;
            if (uLength <= modelZero)
                return j == 0 || j + 1 == countV;
            if (vLength <= modelZero)
                return i == 0 || i + 1 == countU;
            return Math.Abs(nextU.Divide(uLength).Dot(nextV.Divide(vLength))) <= .8;
        }
    }

    internal Point2d RefineControlNetPointSeed(Point3d target, int indexU, int indexV) =>
        RefineControlNetPointSeed(target, indexU, indexV, GetDropScale(target));

    private Point2d RefineControlNetPointSeed(Point3d target, int indexU, int indexV, double scale)
    {
        var start = GetGrevilleCoordinates(indexU, indexV);
        var origin = ReadRelativeControl(indexU, indexV, target, scale);
        var zero = ControlNetZero / scale;
        var u = RefineAxis(indexU, ControlPointCountU, start.X, alongU: true);
        var v = RefineAxis(indexV, ControlPointCountV, start.Y, alongU: false);
        return new(u, v);

        double RefineAxis(int index, int count, double parameter, bool alongU)
        {
            var lower = index > 0 ? Leg(index - 1) : 0;
            var higher = index + 1 < count ? Leg(index + 1) : 0;
            var shift = higher - lower;
            if (Math.Abs(shift) <= ControlNetParameterZero)
                return parameter;
            var neighbor = index + Math.Sign(shift);
            var greville = alongU ? GetGrevilleCoordinates(neighbor, indexV).X : GetGrevilleCoordinates(indexU, neighbor).Y;
            return double.Lerp(parameter, greville, Math.Abs(shift));

            double Leg(int neighborIndex)
            {
                var neighbor = alongU ? ReadRelativeControl(neighborIndex, indexV, target, scale) :
                    ReadRelativeControl(indexU, neighborIndex, target, scale);
                return Math.Clamp(ControlLegFraction(origin, neighbor, zero), 0, .5);
            }
        }
    }

    private Point2d SelectControlNetPointSeed(Point3d target, Bounds2d bounds, double scale)
    {
        var triangle = ReadControlNetPointSeed(target, bounds, scale);
        double triangleDistance;
        try
        {
            if (!triangle.IsSuspicious)
                return triangle.Parameters;
            triangleDistance = SurfaceDistance(triangle.Parameters);
        }
        catch (ArithmeticException)
        {
            return triangle.Parameters;
        }
        var near = triangle.AverageSpacing / 100;
        if (triangle.Distance < near && triangleDistance < near)
            return triangle.Parameters;

        var leg = ReadControlNetLegSeed(target, bounds, scale, farthest: false);
        try
        {
            return SurfaceDistance(leg) <= triangleDistance ? leg : triangle.Parameters;
        }
        catch (ArithmeticException)
        {
            return triangle.Parameters;
        }

        double SurfaceDistance(Point2d uv) => Evaluate(uv.X, uv.Y).OffsetFrom(target).Length;
    }

    internal Point2d ReadFarthestControlNetSeed(Point3d target, Bounds2d bounds) =>
        ReadControlNetLegSeed(target, bounds, GetDropScale(target), farthest: true);

    private Point2d ReadControlNetLegSeed(Point3d target, Bounds2d bounds, double scale, bool farthest)
    {
        var best = double.PositiveInfinity;
        var indexU = 0;
        var indexV = 0;
        var zero = ControlNetZero / scale;
        for (var i = 0; i < ControlPointCountU; i++)
        for (var j = 0; j < ControlPointCountV; j++)
        {
            var distance = ReadRelativeControl(i, j, target, scale).Length;
            var score = farthest ? -distance : distance;
            if (score > best + zero)
                continue;
            best = Math.Min(best, score);
            indexU = i;
            indexV = j;
        }
        (indexU, indexV) = ChooseControlNetSeam(indexU, indexV, target, scale);
        return bounds.Clamp(RefineControlNetPointSeed(target, indexU, indexV, scale));
    }

    internal (int U, int V) ChooseControlNetSeam(int indexU, int indexV, Point3d target) =>
        ChooseControlNetSeam(indexU, indexV, target, GetDropScale(target));

    private (int U, int V) ChooseControlNetSeam(int indexU, int indexV, Point3d target, double scale,
        double[]? directional = null)
    {
        var zero = ControlNetZero / scale;
        var countU = ControlPointCountU;
        var countV = ControlPointCountV;
        if (countU > 2 && (indexU == 0 || indexU + 1 == countU))
        {
            var last = (countU - 1) * _countV + indexV;
            if (_controlPoints[indexV].OffsetFrom(_controlPoints[last]).Length <= ControlNetZero)
                indexU = KeepFirst(indexV, _countV + indexV, last - _countV) ? 0 : countU - 1;
        }
        if (countV > 2 && (indexV == 0 || indexV + 1 == countV))
        {
            var first = indexU * _countV;
            var last = first + countV - 1;
            if (_controlPoints[first].OffsetFrom(_controlPoints[last]).Length <= ControlNetZero)
                indexV = KeepFirst(first, first + 1, last - 1) ? 0 : countV - 1;
        }
        return (indexU, indexV);

        bool KeepFirst(int originIndex, int next, int previous)
        {
            if (directional is not null)
                return directional[next] >= directional[previous];
            var origin = _controlPoints[originIndex].OffsetFrom(target).Divide(scale);
            var nextPoint = _controlPoints[next].OffsetFrom(target).Divide(scale);
            var previousPoint = _controlPoints[previous].OffsetFrom(target).Divide(scale);
            return ControlLegFraction(origin, nextPoint, zero) >= ControlLegFraction(origin, previousPoint, zero);
        }
    }

    private Vector3d ReadRelativeControl(int u, int v, Point3d target, double scale) =>
        _controlPoints[u * _countV + v].OffsetFrom(target).Divide(scale);

    private static (double Distance, Point2d Parameters) ReadControlTriangle(Vector3d a, Vector3d b, Vector3d c, double zero)
    {
        var ab = b.Subtract(a);
        var ac = c.Subtract(a);
        if (!PlanarGeometry.TryDecomposeVector(ab, ac, a.Scale(-1), out var projection))
        {
            // The seed keeps the parameters on both incident legs even when the nearer leg supplies the distance.
            var u = Math.Clamp(ControlLegFraction(a, b, zero), 0, 1);
            var v = Math.Clamp(ControlLegFraction(a, c, zero), 0, 1);
            return (Math.Min(a.Add(ab.Scale(u)).Length, a.Add(ac.Scale(v)).Length), new(u, v));
        }
        var (s, t) = projection;
        if (s <= 0 || t <= 0)
            (s, t) = (Math.Clamp(s, 0, 1), Math.Clamp(t, 0, 1));
        else if (s + t > 1)
        {
            t = Math.Clamp(ControlLegFraction(b, c, zero), 0, 1);
            s = 1 - t;
        }
        return (a.Add(ab.Scale(s)).Add(ac.Scale(t)).Length, new(s, t));
    }

    private static double ControlLegFraction(Vector3d origin, Vector3d neighbor, double zero)
    {
        var leg = neighbor.Subtract(origin);
        var length = leg.Length;
        return length == 0 || length < zero ? 0 : -origin.Dot(leg.Divide(length)) / length;
    }
}
